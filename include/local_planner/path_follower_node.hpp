// Copyright 2026 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef LOCAL_PLANNER__PATH_FOLLOWER_NODE_HPP_
#define LOCAL_PLANNER__PATH_FOLLOWER_NODE_HPP_

#include <memory>
#include <string>

#include "example_interfaces/msg/float32.hpp"
#include "example_interfaces/msg/int8.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace local_planner
{

class PathFollowerNode : public rclcpp::Node
{
public:
  explicit PathFollowerNode(const rclcpp::NodeOptions & options);
  ~PathFollowerNode() override = default;

private:
  // Callback functions
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg);
  void joystickCallback(const sensor_msgs::msg::Joy::ConstSharedPtr msg);
  void speedCallback(const example_interfaces::msg::Float32::ConstSharedPtr msg);
  void stopCallback(const example_interfaces::msg::Int8::ConstSharedPtr msg);

  // Main control function
  void controlTimerCallback();

  // Helper functions
  bool updateRobotPose();

  // Subscribers
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joystick_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::Subscription<example_interfaces::msg::Int8>::SharedPtr stop_sub_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;

  // Timer
  rclcpp::TimerBase::SharedPtr control_timer_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Parameters
  std::string base_frame_;
  std::string lidar_frame_;
  int pub_skip_num_;
  bool two_way_drive_;
  double look_ahead_distance_;
  double yaw_rate_gain_;
  double stop_yaw_rate_gain_;
  double max_yaw_rate_;
  double max_speed_;
  double max_acceleration_;
  double switch_time_threshold_;
  double direction_diff_threshold_;
  double stop_distance_threshold_;
  double slow_down_distance_threshold_;
  bool use_inclination_rate_to_slow_;
  double inclination_rate_threshold_;
  double slow_rate_1_;
  double slow_rate_2_;
  double slow_time_1_;
  double slow_time_2_;
  bool use_inclination_to_stop_;
  double inclination_threshold_;
  double stop_time_;
  bool no_rotation_at_stop_;
  bool no_rotation_at_goal_;
  bool autonomy_mode_;
  double autonomy_speed_;
  double joy_to_speed_delay_;

  // State variables
  double joy_speed_;
  double joy_speed_raw_;
  double joy_yaw_;
  int safety_stop_;
  rclcpp::Time joy_time_;

  // Robot pose from TF
  double vehicle_x_;
  double vehicle_y_;
  double vehicle_z_;
  double vehicle_roll_;
  double vehicle_pitch_;
  double vehicle_yaw_;

  // Recorded robot pose when path received
  double vehicle_x_recorded_;
  double vehicle_y_recorded_;
  double vehicle_z_recorded_;
  double vehicle_roll_recorded_;
  double vehicle_pitch_recorded_;
  double vehicle_yaw_recorded_;

  // Control variables
  double vehicle_yaw_rate_;
  double vehicle_speed_;
  int pub_skip_count_;

  // Path following state
  nav_msgs::msg::Path current_path_;
  int path_point_id_;
  bool path_initialized_;
  bool navigate_forward_;
  rclcpp::Time switch_time_;
  rclcpp::Time slow_init_time_;
  rclcpp::Time stop_init_time_;
  bool stop_initialized_;
};

}  // namespace local_planner

#endif  // LOCAL_PLANNER__PATH_FOLLOWER_NODE_HPP_
