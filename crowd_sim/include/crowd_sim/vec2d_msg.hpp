#pragma once
// vec2d_list <-> std_msgs/Float64MultiArray as a flat [x0, y0, x1, y1, ...] list.
// Used for the crowd's ground-truth agent positions and velocities.
#include "std_msgs/msg/float64_multi_array.hpp"
#include "crowd_sim/utils.hpp"

inline std_msgs::msg::Float64MultiArray vec2d_list_to_msg(const vec2d_list& v) {
  std_msgs::msg::Float64MultiArray msg;
  msg.data.reserve(v.size() * 2);
  for (const Eigen::Vector2d& p : v) {
    msg.data.push_back(p.x());
    msg.data.push_back(p.y());
  }
  return msg;
}

inline vec2d_list msg_to_vec2d_list(const std_msgs::msg::Float64MultiArray& msg) {
  vec2d_list v;
  v.reserve(msg.data.size() / 2);
  for (size_t i = 0; i + 1 < msg.data.size(); i += 2)
    v.emplace_back(msg.data[i], msg.data[i + 1]);
  return v;
}
