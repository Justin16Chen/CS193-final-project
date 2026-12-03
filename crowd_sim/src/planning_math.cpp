#include "crowd_sim/planning_math.hpp"
#include "crowd_sim/match.hpp"
#include <cmath>

vec2d_list estimate_velocities(vec2d_list old_positions,
                                          vec2d_list new_positions,
                                          double dt, double d_max, double max_speed) {
    std::vector<Vector2d> vel(new_positions.size(), Vector2d::Zero());
    if (dt < 1e-5)
      return vel;

    MatchResult r = match(old_positions, new_positions, d_max);
    for (auto [i, j] : r.matches) {
        Vector2d v = (new_positions[j] - old_positions[i]) / dt;
        // a single noisy frame (small dt or estimate jitter) must not produce
        // an implausible speed that flings the predicted agent out of the scene
        double speed = v.norm();
        if (speed > max_speed)
            v *= max_speed / speed;
        vel[j] = v;
    }

    return vel;
}


// estimates the future positions of the agents time seconds in the future
// estimation because it is assuming constant velocity
vec2d_list get_future_positions(const vec2d_list& positions, const vec2d_list& velocities, double time) {
  vec2d_list future_positions(positions.size(), Vector2d::Zero());
  for (unsigned long int i = 0; i < positions.size(); i++) {
    future_positions[i] = positions[i] + velocities[i] * time;
  }
  return future_positions;
}

// estimates future robot position using kinematic bycicle model
Vector2d get_future_robot_position(Vector2d robot_position, double robot_heading, OutputInfo output_info) {
  Vector2d local_displacement;
  double linear_distance = output_info.speed * output_info.time;
  if (std::abs(output_info.ang_vel) < 0.00001) { // practically a straight line
    local_displacement = Vector2d(linear_distance, 0);
  }
  else {
    // if ang_vel is negative, the radius will be negative
    double radius = output_info.speed / output_info.ang_vel;
    double angle_traveled = output_info.ang_vel * output_info.time; 
    local_displacement = Vector2d(radius * sin(angle_traveled), radius * (1 - cos(angle_traveled)));
  }
  // need to convert local_displacement from robot's frame of reference to global frame of reference
  return Eigen::Rotation2Dd(robot_heading) * local_displacement + robot_position;
}

double calculate_dist_cost(PredictParams predict_params, const vec2d_list& positions, Vector2d robot_position) {
  if (positions.size() == 0) {
    return 0;
  }
  // gaussian cost per agent
  double two_b_sq = 2. * predict_params.dist_cost_guassian_b * predict_params.dist_cost_guassian_b;
  double total = 0;
  for (Vector2d position : positions) {
    double dist_sq = (position - robot_position).squaredNorm();
    if (!std::isfinite(dist_sq))
      continue;  // never let a bad estimate silently zero the cost
    double amount = std::exp(-dist_sq / two_b_sq);
    // weight the ones that are too close much harsher
    if (sqrt(dist_sq) < predict_params.min_valid_dist)
      amount *= predict_params.too_close_cost;
    total += amount;
  }
  return predict_params.dist_cost * total;
}

/*
 * robot_position and robot_heading are the CURRENT position and heading of the robot.
 * Returns away_from_goal_cost * (closest distance between the goal and the path the
 * robot actually drives during output_info.time). Passing through the goal costs 0,
 * so fast candidates are not penalised for overshooting.
 */
double calculate_dist_from_goal_cost(PredictParams predict_params, Vector2d robot_position, double robot_heading,
  Vector2d goal_position, OutputInfo output_info) {

  // motion is characterized with a line equation
  if (std::abs(output_info.ang_vel) < 1e-3) {
    // parametric line equation: r(t)=(a t + c, b t + d), direction (a,b) is a unit
    // vector so t is distance along the line; robot_position = (c,d)
    Vector2d direction = Vector2d(cos(robot_heading), sin(robot_heading));
    double min_cost_t = direction.dot(goal_position - robot_position);
    double max_t = output_info.speed * output_info.time;
    if (min_cost_t > max_t || min_cost_t < 0)
      min_cost_t = max_t;
    Vector2d point_at_min = direction * min_cost_t + robot_position;
    double dist_at_min = (point_at_min - goal_position).norm();
    return predict_params.away_from_goal_cost * dist_at_min;
  }

  // motion is characterized with a circle: in the robot frame (robot at the origin
  // heading +x) the circle is centred at (0, radius) and the point at arc angle phi
  // is centre + radius * (sin phi, -cos phi). phi runs from 0 to ang_vel * time.
  double radius = output_info.speed / output_info.ang_vel; // negative for a right turn
  Vector2d goal_rel_robot = Eigen::Rotation2Dd(-robot_heading) * (goal_position - robot_position);
  Vector2d goal_rel_circle = goal_rel_robot - Vector2d(0, radius);
  double sign_radius = std::copysign(1.0, radius);
  // arc angle of the closest point on the full circle: where the ray from the centre
  // through the goal meets the circle. The sign folds in because a negative radius
  // flips which way (sin phi, -cos phi) points along that ray.
  double angle_to_goal = atan2(sign_radius * goal_rel_circle.x(), -sign_radius * goal_rel_circle.y());
  double angle_traveled = output_info.ang_vel * output_info.time;
  // in range only if the closest point lies on the traveled arc: same direction as the
  // turn and not further around than the arc goes
  bool same_direction = angle_to_goal * angle_traveled >= 0;
  if (same_direction && std::abs(angle_to_goal) <= std::abs(angle_traveled)) {
    double dist_at_min = std::abs(goal_rel_circle.norm() - std::abs(radius));
    return predict_params.away_from_goal_cost * dist_at_min;
  }
  // otherwise the endpoint of the arc
  Vector2d final_robot_position = get_future_robot_position(robot_position, robot_heading, output_info);
  double dist_end = (goal_position - final_robot_position).norm();
  return predict_params.away_from_goal_cost * dist_end;
}

// dont want the robot to jitter between multiple valid outputs
// so penalzie the output based on how different it is from previous one
double calculate_diff_from_prev_output_cost(PredictParams predict_params, OutputInfo cur_output, OutputInfo prev_output) {
  if (predict_params.diff_from_prev_output_cost < 0.0001)
    return 0;
  double prev_angle_traveled = prev_output.ang_vel * prev_output.time;
  double cur_angle_traveled = cur_output.ang_vel * cur_output.time;
  Vector2d prev_vel = Vector2d(cos(prev_angle_traveled), sin(prev_angle_traveled)) * prev_output.speed;
  Vector2d cur_vel = Vector2d(cos(cur_angle_traveled), sin(cur_angle_traveled)) * cur_output.speed;
  return (cur_vel - prev_vel).squaredNorm() * predict_params.diff_from_prev_output_cost;
}

// sometimes robot was going unecessarily slow so this cost pushes the robot to a desired speed 
// that I have control over
double calculate_diff_from_preferred_speed_cost(PredictParams predict_params,
  double cur_speed) {
    double diff = std::abs(cur_speed - predict_params.preferred_speed);
    return diff * diff * predict_params.diff_from_preferred_speed_cost;
}
