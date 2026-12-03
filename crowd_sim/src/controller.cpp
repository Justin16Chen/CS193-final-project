#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "crowd_sim/lidar.hpp"
#include "crowd_sim/path_planning.hpp"
#include "crowd_sim/utils.hpp"
#include "crowd_sim/rviz_helper.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "crowd_sim/vec2d_msg.hpp"
#include "ros_gz_interfaces/srv/set_entity_pose.hpp"
#include "ros_gz_interfaces/msg/entity.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using rclcpp::Node;
using rclcpp::Subscription;
using rclcpp::Publisher;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::Imu;
using geometry_msgs::msg::Twist;
using std::shared_ptr;
using visualization_msgs::msg::MarkerArray;
using visualization_msgs::msg::Marker;
using nav_msgs::msg::Odometry;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::Point;
using std_srvs::srv::Trigger;
using std_msgs::msg::Float64MultiArray;
using ros_gz_interfaces::srv::SetEntityPose;
using ros_gz_interfaces::msg::Entity;
using Eigen::Vector3d;


class Controller : public Node {
public:
  Controller() : Node("controller") {
    initial_pose_ = get_initial_pose_();
    goal_position_=  get_goal_position_();
    goal_dist_threshold_squared_ = get_goal_dist_threshold_squared_();
    use_ground_truth_pose_ = get_use_ground_truth_pose_();

    EstimationParams est_params = get_estimation_params_();
    SmoothParams smooth_params = get_smooth_params_();
    declare_predict_params_();
    predict_params_ = read_predict_params_();

    // since predict_params.yaml is live, need to dynamically reload params
    // this callback is called when params are changed
    // it updated predict_params_ (instance data) so future calls to the path palnning
    // algorithm use the updated parameters
    param_cb_handle_ = add_post_set_parameters_callback(
      [this] (const std::vector<rclcpp::Parameter>& params) {
        for (const auto& p : params) {
          if (p.get_name().rfind("predict_params.", 0) == 0) {
            predict_params_ = read_predict_params_();
            RCLCPP_INFO(get_logger(), "predict_params updated (%s)", p.get_name().c_str());
            return;
          }
        }
      });

    // rerun the planner on the inputs from the most recent scan and republishes the cost grid
    // helpful when tuning with the plot costs node
    replan_srv_ = create_service<Trigger>("~/replan",
      [this, smooth_params] (const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        if (prev_agent_vels_.empty()) {
          res->success = false;
          res->message = "no lidar scan processed yet, nothing to replan from";
          return;
        }
        Pose lidar_pose = use_ground_truth_pose_ ? get_ground_truth_lidar_pose() : get_lidar_pose();
        vec2d_list vel = use_ground_truth_agents_ ? prev_agent_vels_.back()
                                                  : smooth_velocities(prev_agent_vels_, smooth_params);
        PlanResult plan = calculate_output(prev_agent_pos_, vel,
          predict_params_, lidar_pose, goal_position_, prev_output_);
        publish_cost_grid_(plan.grid);
        res->success = true;
        res->message = "speed " + std::to_string(plan.cmd.linear.x) +
          " m/s, ang vel " + std::to_string(RAD2DEG(plan.cmd.angular.z)) + " deg/s";
      });

    set_pose_client_ = create_client<SetEntityPose>("/world/crowd_world/set_pose");

    // put the robot back at its start pose with the original goal
    // command is ros2 service call /controller/reset std_srvs/srv/Trigger
    reset_srv_ = create_service<Trigger>("~/reset",
      [this] (const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        Pose start_pose = read_initial_pose_();
        if (!teleport_robot_(start_pose)) {
          res->success = false;
          res->message = "set_pose service not available; robot not reset";
          return;
        }
        goal_position_ = read_goal_position_();
        prev_agent_pos_.clear();
        prev_agent_vels_.clear();
        last_update_time_ = now();
        res->success = true;
        res->message = "robot reset to start pose, goal (" + std::to_string(goal_position_.x()) +
          ", " + std::to_string(goal_position_.y()) + ")";
        RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
      });

    lidar_pos_pub_ = create_publisher<Marker>("lidar_position", 10);
    robot_heading_pub_ = create_publisher<Marker>("robot_heading", 10);
    goal_pos_pub_= create_publisher<Marker>("goal_position", 10);

    odo_sub_ = create_subscription<Odometry>("model/robot/odometry", 10, [this] (const Odometry& odo) {
      odo_pose_ = odo.pose.pose;
      Pose lidar_pose = use_ground_truth_pose_? get_ground_truth_lidar_pose() : get_lidar_pose();
      Vector3d lidar_position = Vector3d(lidar_pose.position.x, lidar_pose.position.y, 0.);
      Vector3d lidar_to_goal = lidar_position - Vector3d(goal_position_.x(), goal_position_.y(), 0);
      // when car gets close enough to the goal, update the goal and reorient the car
      if (lidar_to_goal.squaredNorm() < goal_dist_threshold_squared_) {
        goal_position_ = reassign_goal_position_(goal_position_);
        face_goal_();
      }
      // publish poses for rviz
      double yaw = tf2::getYaw(get_odo_pose().orientation);
      lidar_pos_pub_->publish(create_marker_cylinder("lidar_position", 0, now(),
        lidar_position, 0.1, 1.5,
        make_color(0.2, 0.9, 0.2, 1.)));
      robot_heading_pub_->publish(create_marker_arrow("robot_heading", 0, now(),
        lidar_position, lidar_position + Vector3d(cos(yaw), sin(yaw), 0),
        make_color(0.2, 0.9, 0.2, 1.)));
      goal_pos_pub_->publish(create_marker_cylinder("goal_position", 0, now(),
        Vector3d(goal_position_.x(), goal_position_.y(), 0.), 0.1, 1.5,
        make_color(0.2, 0.2, 0.9, 1.)));
    });

    ground_truth_position_pub_ = create_publisher<Marker>("ground_truth_lidar_position", 10);
    ground_truth_heading_pub_ = create_publisher<Marker>("ground_truth_robot_heading", 10);
    ground_truth_sub_ = create_subscription<Odometry>("model/robot/ground_truth", 10, [this] (const Odometry &odo) {
      ground_truth_odo_pose_ = odo.pose.pose;
      Pose gt_lidar_pose = get_ground_truth_lidar_pose();
      Vector3d gt_lidar_position = Vector3d(gt_lidar_pose.position.x, gt_lidar_pose.position.y, 0);
      double yaw = tf2::getYaw(gt_lidar_pose.orientation);

      ground_truth_position_pub_->publish(create_marker_cylinder("ground_truth_lidar_position", 0, now(),
        gt_lidar_position, 0.1, 1.5,
        make_color(0.2, 0.5, 0.9, 0.9)));
      ground_truth_heading_pub_->publish(create_marker_arrow("ground_truth_robot_heading", 0, now(),
        gt_lidar_position, gt_lidar_position + Vector3d(cos(yaw), sin(yaw), 0),
        make_color(0.2, 0.5, 0.9, 1.)));
    });

    est_agent_pos_pub_ = create_publisher<MarkerArray>("est_agent_positions", 10);
    est_agent_vel_pub_ = create_publisher<MarkerArray>("est_agent_velocities", 10);
    lidar_pub_ = create_publisher<MarkerArray>("lidar_distances", 10);
    cmd_vel_pub_ = create_publisher<Twist>("cmd_vel", 10);
    // trainsient local means the latest grid stays cached
    // so any subscribers that subscribe even after the message has been published still recieve the message
    cost_grid_pub_ = create_publisher<CostGrid>("cost_grid", rclcpp::QoS(1).transient_local());

    use_ground_truth_agents_ = est_params.use_ground_truth;
    // using Float64MultiArray message type to represent list of vector2ds
    gt_agent_pos_sub_ = create_subscription<Float64MultiArray>("ground_truth_agent_positions", 10,
      [this] (const Float64MultiArray& msg) { gt_agent_pos_ = msg_to_vec2d_list(msg); });
    gt_agent_vel_sub_ = create_subscription<Float64MultiArray>("ground_truth_agent_velocities", 10,
      [this] (const Float64MultiArray& msg) { gt_agent_vel_ = msg_to_vec2d_list(msg); });
    if (use_ground_truth_agents_)
      RCLCPP_INFO(get_logger(), "est_params.use_ground_truth: planning on the crowd's true agent positions and velocities");

    last_update_time_ = now();
    scan_sub_ = create_subscription<LaserScan>("lidar", 10,
      [this, est_params, smooth_params] (const LaserScan & raw_scan) {
        rclcpp::Time t = now();
        double dt = std::clamp((t - last_update_time_).seconds(), 0.0, kMaxDt);
        last_update_time_ = t;

        Pose lidar_pose = use_ground_truth_pose_ ? get_ground_truth_lidar_pose() : get_lidar_pose();
        lidar_pub_->publish(create_lidar_markers(raw_scan, now(), lidar_pose));

        vec2d_list est_agent_pos;
        vec2d_list est_agent_vel;
        // lots of different cases for what the estimated agent positions and velocities could be
        if (use_ground_truth_agents_) {
          est_agent_pos = gt_agent_pos_;
          est_agent_vel = gt_agent_vel_;
          if (est_agent_vel.size() != est_agent_pos.size())  // topics arrive separately; never mismatch
            est_agent_vel.assign(est_agent_pos.size(), Vector2d::Zero());
        }
        else {
          est_agent_pos = estimate_agent_positions(raw_scan, est_params, lidar_pose);
          if (dt <= 0.01) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
              "scan arrived with no sim-time advance (dt=0); agent velocities set to zero this cycle");
            if (!prev_agent_vels_.empty() && prev_agent_vels_.back().size() == est_agent_pos.size())
              est_agent_vel = prev_agent_vels_.back();
            else
              est_agent_vel.assign(est_agent_pos.size(), Vector2d::Zero());
          }
          else {
            est_agent_vel = estimate_velocities(prev_agent_pos_, est_agent_pos, dt,
              est_params.max_position_dist_diff, est_params.max_agent_speed);
          }
        }
        est_agent_pos_pub_->publish(create_est_position_markers(est_agent_pos, now()));

        prev_agent_vels_.push_back(est_agent_vel);
        // only smooth if not using ground truth
        // when using ground truth smoothing would only add lag
        vec2d_list smoothed_vel = use_ground_truth_agents_ ? est_agent_vel
                                                           : smooth_velocities(prev_agent_vels_, smooth_params);
        est_agent_vel_pub_->publish(create_velocity_markers(est_agent_pos, smoothed_vel, now()));

        prev_agent_pos_ = est_agent_pos;
        if (prev_agent_vels_.size() > smooth_params.weights.size()) {
          prev_agent_vels_.erase(prev_agent_vels_.begin());
        }

        // calling the path planning algorithm
        PlanResult plan = calculate_output(est_agent_pos, smoothed_vel, predict_params_, lidar_pose, goal_position_, prev_output_);
        Twist commanded_output = plan.cmd;
        publish_cost_grid_(plan.grid);
        cmd_vel_pub_->publish(commanded_output);
        cmd_vel_pub_->publish(commanded_output);
        prev_output_ = commanded_output; // previous output required by path planning algorithm so store it
      }
    );
  }

  // gazebo odometry assumes robot starts at (0,0,0deg) and does not consider initial pose
  // need to transform raw odometry pose with respect to initial pose
  Pose get_odo_pose() {
    tf2::Transform t_init, t_odo;
    tf2::fromMsg(initial_pose_, t_init);
    tf2::fromMsg(odo_pose_, t_odo);
    Pose out;
    tf2::toMsg(t_init * t_odo, out);
    return out;
  }
  Pose get_ground_truth_odo_pose() {
    return ground_truth_odo_pose_;
  }

  // lidar pose is offset from odometry pose by set amount
  // need to transform odo pose by that offset to get lidar pose
  Pose get_lidar_pose() {
    tf2::Transform t_robot, t_lidar;
    tf2::fromMsg(get_odo_pose(), t_robot);
    t_lidar.setIdentity();
    t_lidar.setOrigin(tf2::Vector3(kLidarOffsetX, kLidarOffsetY, kLidarOffsetZ));

    Pose out;
    tf2::toMsg(t_robot * t_lidar, out);
    return out;
  }
  Pose get_ground_truth_lidar_pose() {
    tf2::Transform t_robot, t_lidar;
    tf2::fromMsg(get_ground_truth_odo_pose(), t_robot);
    t_lidar.setIdentity();
    t_lidar.setOrigin(tf2::Vector3(kLidarOffsetX, kLidarOffsetY, kLidarOffsetZ));
    Pose out;
    tf2::toMsg(t_robot * t_lidar, out);
    return out;
  }
private:
  static constexpr double kMaxDt = 0.1; // seconds
  // lidar_frame relative to the model origin (chassis at x=0.1667, lidar 0.3333 above chassis)
  // model origin height when the wheels rest on the ground (matches build_sdf.py)
  static constexpr double kSpawnZ = 0.105;
  static constexpr double kLidarOffsetX = 0.1667;
  static constexpr double kLidarOffsetY = 0.0;
  static constexpr double kLidarOffsetZ = 0.1333 + 0.3333;
  shared_ptr<Subscription<LaserScan>> scan_sub_;
  shared_ptr<Subscription<Odometry>> odo_sub_;
  shared_ptr<Subscription<Odometry>> ground_truth_sub_;
  shared_ptr<Subscription<Float64MultiArray>> gt_agent_pos_sub_;
  shared_ptr<Subscription<Float64MultiArray>> gt_agent_vel_sub_;
  shared_ptr<Publisher<Marker>> ground_truth_position_pub_;
  shared_ptr<Publisher<Marker>> ground_truth_heading_pub_;
  shared_ptr<Publisher<Twist>> cmd_vel_pub_;
  shared_ptr<Publisher<CostGrid>> cost_grid_pub_;
  shared_ptr<rclcpp::Service<Trigger>> replan_srv_;
  shared_ptr<rclcpp::Client<SetEntityPose>> set_pose_client_;
  shared_ptr<rclcpp::Service<Trigger>> reset_srv_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  shared_ptr<Publisher<MarkerArray>> lidar_pub_;
  shared_ptr<Publisher<MarkerArray>> est_agent_pos_pub_;
  shared_ptr<Publisher<MarkerArray>> est_agent_vel_pub_;
  shared_ptr<Publisher<Marker>> lidar_pos_pub_;
  shared_ptr<Publisher<Marker>> robot_heading_pub_;
  shared_ptr<Publisher<Marker>> goal_pos_pub_;

  rclcpp::Time last_update_time_;
  Pose initial_pose_;
  Vector2d goal_position_;
  double goal_dist_threshold_squared_;
  Pose odo_pose_;
  Pose ground_truth_odo_pose_;
  bool prev_less_than_range = false;
  vec2d_list prev_agent_pos_;
  std::vector<vec2d_list> prev_agent_vels_;
  Twist prev_output_;
  bool use_ground_truth_pose_;
  bool use_ground_truth_agents_ = false;
  vec2d_list gt_agent_pos_;   // latest from the crowd node
  vec2d_list gt_agent_vel_;

  // live planner params + inputs of the last scan, for the replan service
  PredictParams predict_params_;

  void publish_cost_grid_(CostGrid grid) {
    grid.header.stamp = now();
    grid.header.frame_id = "world";
    cost_grid_pub_->publish(grid);
  }

  // all the private functions below are helper functions to read in parameters and build structs from parameters
  Pose get_initial_pose_() {
    declare_parameter("start_x", 0.);
    declare_parameter("start_y", 0.);
    declare_parameter("start_yaw", 0.);
    return read_initial_pose_();
  }
  Pose read_initial_pose_() {
    double start_x = get_parameter("start_x").as_double();
    double start_y = get_parameter("start_y").as_double();
    double start_yaw = get_parameter("start_yaw").as_double();
    Pose initial_pose;
    initial_pose.position.x = start_x;
    initial_pose.position.y = start_y;
    initial_pose.position.z = 0.105;
    initial_pose.orientation.x = 0;
    initial_pose.orientation.y = 0;
    initial_pose.orientation.z = std::sin(start_yaw * 0.5);
    initial_pose.orientation.w = std::cos(start_yaw * 0.5);
    return initial_pose;
  }
  Vector2d get_goal_position_() {
    declare_parameter("goal_x", 0.);
    declare_parameter("goal_y", 0.);
    return read_goal_position_();
  }
  Vector2d read_goal_position_() {
    return Vector2d(
      get_parameter("goal_x").as_double(),
      get_parameter("goal_y").as_double()
    );
  }
  double get_goal_dist_threshold_squared_() {
    declare_parameter("goal_dist_threshold", 0.5);
    double dist = get_parameter("goal_dist_threshold").as_double();
    return dist * dist;
  }
  bool get_use_ground_truth_pose_() {
    declare_parameter("use_ground_truth_pose", true);
    return get_parameter("use_ground_truth_pose").as_bool();
  }
  EstimationParams get_estimation_params_() {
    declare_parameter("est_params.max_dist_diff", 0.2);
    declare_parameter("est_params.agent_width", 0.4);
    declare_parameter("est_params.max_position_dist_diff", 0.2);
    declare_parameter("est_params.max_agent_speed", 2.0);
    declare_parameter("est_params.use_ground_truth", false);
    double max_dist_diff = get_parameter("est_params.max_dist_diff").as_double();
    double agent_width = get_parameter("est_params.agent_width").as_double();
    double max_position_dist_diff = get_parameter("est_params.max_position_dist_diff").as_double();
    return EstimationParams{
      .max_lidar_dist_diff = max_dist_diff,
      .agent_width = agent_width,
      .max_position_dist_diff = max_position_dist_diff,
      .max_agent_speed = get_parameter("est_params.max_agent_speed").as_double(),
      .use_ground_truth = get_parameter("est_params.use_ground_truth").as_bool()
    };
  }
  SmoothParams get_smooth_params_() {
    declare_parameter("smooth_params.weights", std::vector<double>{1.0, 1.0, 1.0, 1.0, 1.0});
    std::vector<double> vel_weights = get_parameter("smooth_params.weights").as_double_array();
    return SmoothParams{
      .weights = vel_weights
    };
  }

  
  Vector2d reassign_goal_position_(Vector2d old_goal) {
    return Vector2d(-old_goal.x(), old_goal.y());
  }

  // teleport the robot in Gazebo to new_pose, reanchor the wheel odometry
  // so the estimated pose matches, and stop the robot so the planner doesn't have any old velocity
  // returns false if the set_pose service is unavailable.
  bool teleport_robot_(Pose new_pose) {
    if (!set_pose_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "set_pose service not available; cannot move robot");
      return false;
    }
    new_pose.position.z = kSpawnZ;
    auto request = std::make_shared<SetEntityPose::Request>();
    request->entity.name = "robot";
    request->entity.type = Entity::MODEL;
    request->pose = new_pose;
    set_pose_client_->async_send_request(request,
      [this] (rclcpp::Client<SetEntityPose>::SharedFuture f) {
        if (!f.get()->success) {
          RCLCPP_WARN(get_logger(), "set_pose for robot rejected");
        }
      });

    // need to recalculate the new initial pose because gazebo odometry does not know the robot just teleported
    tf2::Transform t_new, t_odo;
    tf2::fromMsg(new_pose, t_new);
    tf2::fromMsg(odo_pose_, t_odo);
    tf2::toMsg(t_new * t_odo.inverse(), initial_pose_);

    Twist stop;
    cmd_vel_pub_->publish(stop);
    prev_output_ = stop;
    return true;
  }

  // turn the robot in place to face goal_position_.
  void face_goal_() {
    Pose robot_pose = use_ground_truth_pose_ ? get_ground_truth_odo_pose() : get_odo_pose();
    double yaw = std::atan2(goal_position_.y() - robot_pose.position.y,
                            goal_position_.x() - robot_pose.position.x);
    Pose new_pose = robot_pose;
    new_pose.orientation.x = 0;
    new_pose.orientation.y = 0;
    new_pose.orientation.z = std::sin(yaw * 0.5);
    new_pose.orientation.w = std::cos(yaw * 0.5);
    if (teleport_robot_(new_pose)) {
      RCLCPP_INFO(get_logger(), "goal reached; new goal (%.2f, %.2f), robot turned to yaw %.1f deg",
        goal_position_.x(), goal_position_.y(), RAD2DEG(yaw));
    }
  }
  void declare_predict_params_() {
    declare_parameter("predict_params.ahead_time", 0.5);
    declare_parameter("predict_params.time_resolution", 0.5);
    declare_parameter("predict_params.min_speed", 0.5);
    declare_parameter("predict_params.max_speed", 0.5);
    declare_parameter("predict_params.preferred_speed", 0.5);
    declare_parameter("predict_params.speed_resolution", 0.5);
    declare_parameter("predict_params.max_angular_vel_deg", 0.5);
    declare_parameter("predict_params.angular_vel_resolution_deg", 0.5);
    declare_parameter("predict_params.dist_cost", 1.);
    declare_parameter("predict_params.dist_cost_guassian_b", 1.);
    declare_parameter("predict_params.min_valid_dist", 0.65);
    declare_parameter("predict_params.too_close_cost", 1.5);
    declare_parameter("predict_params.away_from_goal_cost", 0.5);
    declare_parameter("predict_params.diff_from_prev_output_cost", 0.5);
    declare_parameter("predict_params.diff_from_preferred_speed_cost", 0.5);
  }
  // Reads the current parameter values; safe to call after any parameter update.
  PredictParams read_predict_params_() {
    return PredictParams{
      .ahead_time = get_parameter("predict_params.ahead_time").as_double(),
      .time_resolution = get_parameter("predict_params.time_resolution").as_double(),
      .min_speed = get_parameter("predict_params.min_speed").as_double(),
      .max_speed = get_parameter("predict_params.max_speed").as_double(),
      .preferred_speed = get_parameter("predict_params.preferred_speed").as_double(),
      .speed_resolution = get_parameter("predict_params.speed_resolution").as_double(),
      .max_angular_vel = DEG2RAD(get_parameter("predict_params.max_angular_vel_deg").as_double()),
      .angular_vel_resolution = DEG2RAD(get_parameter("predict_params.angular_vel_resolution_deg").as_double()),
      .dist_cost = get_parameter("predict_params.dist_cost").as_double(),
      .dist_cost_guassian_b = get_parameter("predict_params.dist_cost_guassian_b").as_double(),
      .min_valid_dist = get_parameter("predict_params.min_valid_dist").as_double(),
      .too_close_cost = get_parameter("predict_params.too_close_cost").as_double(),
      .away_from_goal_cost = get_parameter("predict_params.away_from_goal_cost").as_double(),
      .diff_from_prev_output_cost = get_parameter("predict_params.diff_from_prev_output_cost").as_double(),
      .diff_from_preferred_speed_cost = get_parameter("predict_params.diff_from_preferred_speed_cost").as_double()
    };
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Controller>());
  rclcpp::shutdown();
}
