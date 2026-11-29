#pragma once
// Pure math for the path planner. No ROS dependencies so it can be unit tested quickly.

#include <Eigen/Dense>
#include "crowd_sim/utils.hpp"

using Eigen::Vector2d;

// define helpers
#define EPSILON (1e-9)
#define INVALID_CELL (-1)
#define COST_IS_VALID(cost) (std::abs((cost) - INVALID_CELL) > EPSILON)
#define NUM_TIMES(predict) (int)(((predict).ahead_time + EPSILON) / (predict).time_resolution + 1)
#define NUM_SPEEDS(predict) (int)((predict.max_speed - predict.min_speed + EPSILON) / predict.speed_resolution + 1)
#define NUM_ANGULAR_VELS(predict) (int)((2 * predict.max_angular_vel + EPSILON) / predict.angular_vel_resolution + 1)
#define IDX_TO_SPEED(predict, idx) ((predict).min_speed + (idx) * (predict.speed_resolution))
#define IDX_TO_ANGULAR_VEL(predict, idx) (((idx) - (NUM_ANGULAR_VELS(predict) / 2)) * (predict).angular_vel_resolution)
#define IDX_TO_TIME(predict, idx) ((idx) * (predict).time_resolution)
// inverse of IDX_TO_ANGULAR_VEL (nearest grid index; 0 rad/s maps to the centre index)
#define ANGULAR_VEL_TO_IDX(predict, ang_vel) \
  ((int)std::lround((ang_vel) / (predict).angular_vel_resolution) + (NUM_ANGULAR_VELS(predict) / 2))


struct PredictParams {
  double ahead_time;
  double time_resolution;
  double min_speed, max_speed, preferred_speed;
  double speed_resolution;
  double max_angular_vel;
  double angular_vel_resolution;
  double min_valid_dist;
  double dist_cost;
  double dist_cost_guassian_b;
  double away_from_goal_cost;
  double diff_from_prev_output_cost;
  double diff_from_preferred_speed_cost;
};

struct OutputInfo {
  double speed;
  double ang_vel;
  double time;
};

typedef std::vector<std::vector<double>> OutputCost;

// Velocity per NEW position from matched old/new positions. Unmatched agents and a
// non-positive dt give zero velocity (never inf/NaN).
// Matched displacement / dt per agent; each speed is clamped to max_speed.
vec2d_list estimate_velocities(vec2d_list old_positions,
  vec2d_list new_positions, double dt, double d_max = 0.5, double max_speed = 2.0);

// Positions of each agent time seconds ahead, assuming constant velocity.
vec2d_list get_future_positions(const vec2d_list& positions, const vec2d_list& velocities, double time);

// Position of the robot after following a constant-curvature arc described by output_info.
Vector2d get_future_robot_position(Vector2d robot_position, double robot_heading, OutputInfo output_info);

// dist_cost * sum over agents of exp(-d^2 / (2 b^2)), b = dist_cost_guassian_b.
double calculate_dist_cost(PredictParams predict_params, const vec2d_list& positions, Vector2d robot_position, bool& too_close);

// away_from_goal_cost * closest distance between the goal and the path driven during
// output_info.time (straight segment or circular arc). 0 if the path passes through the goal.
double calculate_dist_from_goal_cost(PredictParams predict_params, Vector2d robot_position,
  double robot_heading, Vector2d goal_position, OutputInfo output_info);

// Squared difference between the velocity vectors of two commands, scaled by diff_from_prev_output_cost.
double calculate_diff_from_prev_output_cost(PredictParams predict_params,
  OutputInfo cur_output, OutputInfo prev_output);

double calculate_diff_from_preferred_speed_cost(PredictParams predict_params,
  double cur_speed);
