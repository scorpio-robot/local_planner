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

#include "local_planner/path_follower_node.hpp"

#include <cmath>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace local_planner
{

PathFollowerNode::PathFollowerNode(const rclcpp::NodeOptions & options)
: Node("path_follower", options),
  joy_speed_(0.0),
  joy_speed_raw_(0.0),
  joy_yaw_(0.0),
  safety_stop_(0),
  vehicle_x_(0.0),
  vehicle_y_(0.0),
  vehicle_z_(0.0),
  vehicle_roll_(0.0),
  vehicle_pitch_(0.0),
  vehicle_yaw_(0.0),
  vehicle_x_recorded_(0.0),
  vehicle_y_recorded_(0.0),
  vehicle_z_recorded_(0.0),
  vehicle_roll_recorded_(0.0),
  vehicle_pitch_recorded_(0.0),
  vehicle_yaw_recorded_(0.0),
  vehicle_yaw_rate_(0.0),
  vehicle_speed_(0.0),
  pub_skip_count_(0),
  path_point_id_(0),
  path_initialized_(false),
  navigate_forward_(true),
  stop_initialized_(false)
{
  // Declare and get parameters
  this->declare_parameter("base_frame", "base_link");
  this->declare_parameter("lidar_frame", "mid360");
  this->declare_parameter("pub_skip_num", 1);
  this->declare_parameter("two_way_drive", true);
  this->declare_parameter("look_ahead_distance", 0.5);
  this->declare_parameter("yaw_rate_gain", 7.5);
  this->declare_parameter("stop_yaw_rate_gain", 7.5);
  this->declare_parameter("max_yaw_rate", 45.0);
  this->declare_parameter("max_speed", 1.0);
  this->declare_parameter("max_acceleration", 1.0);
  this->declare_parameter("switch_time_threshold", 1.0);
  this->declare_parameter("direction_diff_threshold", 0.1);
  this->declare_parameter("stop_distance_threshold", 0.2);
  this->declare_parameter("slow_down_distance_threshold", 1.0);
  this->declare_parameter("use_inclination_rate_to_slow", false);
  this->declare_parameter("inclination_rate_threshold", 120.0);
  this->declare_parameter("slow_rate_1", 0.25);
  this->declare_parameter("slow_rate_2", 0.5);
  this->declare_parameter("slow_time_1", 2.0);
  this->declare_parameter("slow_time_2", 2.0);
  this->declare_parameter("use_inclination_to_stop", false);
  this->declare_parameter("inclination_threshold", 45.0);
  this->declare_parameter("stop_time", 5.0);
  this->declare_parameter("no_rotation_at_stop", false);
  this->declare_parameter("no_rotation_at_goal", true);
  this->declare_parameter("autonomy_mode", false);
  this->declare_parameter("autonomy_speed", 1.0);
  this->declare_parameter("joy_to_speed_delay", 2.0);

  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("pub_skip_num", pub_skip_num_);
  this->get_parameter("two_way_drive", two_way_drive_);
  this->get_parameter("look_ahead_distance", look_ahead_distance_);
  this->get_parameter("yaw_rate_gain", yaw_rate_gain_);
  this->get_parameter("stop_yaw_rate_gain", stop_yaw_rate_gain_);
  this->get_parameter("max_yaw_rate", max_yaw_rate_);
  this->get_parameter("max_speed", max_speed_);
  this->get_parameter("max_acceleration", max_acceleration_);
  this->get_parameter("switch_time_threshold", switch_time_threshold_);
  this->get_parameter("direction_diff_threshold", direction_diff_threshold_);
  this->get_parameter("stop_distance_threshold", stop_distance_threshold_);
  this->get_parameter("slow_down_distance_threshold", slow_down_distance_threshold_);
  this->get_parameter("use_inclination_rate_to_slow", use_inclination_rate_to_slow_);
  this->get_parameter("inclination_rate_threshold", inclination_rate_threshold_);
  this->get_parameter("slow_rate_1", slow_rate_1_);
  this->get_parameter("slow_rate_2", slow_rate_2_);
  this->get_parameter("slow_time_1", slow_time_1_);
  this->get_parameter("slow_time_2", slow_time_2_);
  this->get_parameter("use_inclination_to_stop", use_inclination_to_stop_);
  this->get_parameter("inclination_threshold", inclination_threshold_);
  this->get_parameter("stop_time", stop_time_);
  this->get_parameter("no_rotation_at_stop", no_rotation_at_stop_);
  this->get_parameter("no_rotation_at_goal", no_rotation_at_goal_);
  this->get_parameter("autonomy_mode", autonomy_mode_);
  this->get_parameter("autonomy_speed", autonomy_speed_);
  this->get_parameter("joy_to_speed_delay", joy_to_speed_delay_);

  // Initialize TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Initialize time variables
  joy_time_ = this->now();
  switch_time_ = this->now();
  slow_init_time_ = this->now();
  stop_init_time_ = this->now();

  // Set initial speed for autonomy mode
  if (autonomy_mode_) {
    joy_speed_ = autonomy_speed_ / max_speed_;
    if (joy_speed_ < 0.0) {
      joy_speed_ = 0.0;
    } else if (joy_speed_ > 1.0) {
      joy_speed_ = 1.0;
    }
  }

  // Create subscribers
  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    "/path", 5, std::bind(&PathFollowerNode::pathCallback, this, std::placeholders::_1));

  joystick_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "/joy", 5, std::bind(&PathFollowerNode::joystickCallback, this, std::placeholders::_1));

  speed_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    "/speed", 5, std::bind(&PathFollowerNode::speedCallback, this, std::placeholders::_1));

  stop_sub_ = this->create_subscription<example_interfaces::msg::Int8>(
    "/stop", 5, std::bind(&PathFollowerNode::stopCallback, this, std::placeholders::_1));

  // Create publishers
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 5);

  // Create control timer (100 Hz)
  control_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&PathFollowerNode::controlTimerCallback, this));

  RCLCPP_INFO(this->get_logger(), "PathFollowerNode initialized successfully");
}

bool PathFollowerNode::updateRobotPose()
{
  try {
    // Get transform from base_frame to lidar_frame (this is the robot pose in
    // odom frame)
    auto transform_stamped = tf_buffer_->lookupTransform("odom", base_frame_, tf2::TimePointZero);

    // Extract position
    vehicle_x_ = transform_stamped.transform.translation.x;
    vehicle_y_ = transform_stamped.transform.translation.y;
    vehicle_z_ = transform_stamped.transform.translation.z;

    // Extract orientation (RPY)
    tf2::Quaternion quat;
    tf2::fromMsg(transform_stamped.transform.rotation, quat);
    tf2::Matrix3x3 mat(quat);
    mat.getRPY(vehicle_roll_, vehicle_pitch_, vehicle_yaw_);

    // Check for excessive inclination
    if (
      (std::abs(vehicle_roll_) > inclination_threshold_ * M_PI / 180.0 ||
       std::abs(vehicle_pitch_) > inclination_threshold_ * M_PI / 180.0) &&
      use_inclination_to_stop_) {
      if (!stop_initialized_) {
        stop_init_time_ = this->now();
        stop_initialized_ = true;
      }
    }

    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000, "Could not get transform from odom to %s: %s",
      base_frame_.c_str(), ex.what());
    return false;
  }
}

void PathFollowerNode::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg)
{
  // Copy path
  current_path_ = *msg;

  // Update robot pose
  if (!updateRobotPose()) {
    return;
  }

  // Record robot pose when path is received
  vehicle_x_recorded_ = vehicle_x_;
  vehicle_y_recorded_ = vehicle_y_;
  vehicle_z_recorded_ = vehicle_z_;
  vehicle_roll_recorded_ = vehicle_roll_;
  vehicle_pitch_recorded_ = vehicle_pitch_;
  vehicle_yaw_recorded_ = vehicle_yaw_;

  // Reset path following state
  path_point_id_ = 0;
  path_initialized_ = true;
}

void PathFollowerNode::joystickCallback(const sensor_msgs::msg::Joy::ConstSharedPtr msg)
{
  joy_time_ = this->now();

  // Calculate joystick speed
  joy_speed_raw_ = std::sqrt(msg->axes[3] * msg->axes[3] + msg->axes[4] * msg->axes[4]);
  joy_speed_ = joy_speed_raw_;
  if (joy_speed_ > 1.0) {
    joy_speed_ = 1.0;
  }
  if (msg->axes[4] == 0) {
    joy_speed_ = 0.0;
  }

  // Get joystick yaw
  joy_yaw_ = msg->axes[3];
  if (joy_speed_ == 0 && no_rotation_at_stop_) {
    joy_yaw_ = 0.0;
  }

  // Check two-way drive
  if (msg->axes[4] < 0 && !two_way_drive_) {
    joy_speed_ = 0.0;
  }

  // Check autonomy mode button
  if (msg->axes[2] > -0.1) {
    autonomy_mode_ = false;
  } else {
    autonomy_mode_ = true;
  }
}

void PathFollowerNode::speedCallback(const example_interfaces::msg::Float32::ConstSharedPtr msg)
{
  auto current_time = this->now();
  double time_since_joy = (current_time - joy_time_).seconds();

  if (autonomy_mode_ && time_since_joy > joy_to_speed_delay_ && joy_speed_raw_ == 0) {
    joy_speed_ = msg->data / max_speed_;

    if (joy_speed_ < 0.0) {
      joy_speed_ = 0.0;
    } else if (joy_speed_ > 1.0) {
      joy_speed_ = 1.0;
    }
  }
}

void PathFollowerNode::stopCallback(const example_interfaces::msg::Int8::ConstSharedPtr msg)
{
  safety_stop_ = msg->data;
}

void PathFollowerNode::controlTimerCallback()
{
  if (!path_initialized_) {
    return;
  }

  // Update robot pose
  if (!updateRobotPose()) {
    return;
  }

  // Calculate relative vehicle position
  const double cos_yaw_rec = std::cos(vehicle_yaw_recorded_);
  const double sin_yaw_rec = std::sin(vehicle_yaw_recorded_);

  const double vehicle_x_rel = cos_yaw_rec * (vehicle_x_ - vehicle_x_recorded_) +
                               sin_yaw_rec * (vehicle_y_ - vehicle_y_recorded_);
  const double vehicle_y_rel = -sin_yaw_rec * (vehicle_x_ - vehicle_x_recorded_) +
                               cos_yaw_rec * (vehicle_y_ - vehicle_y_recorded_);

  // Get path size and end distance
  const int path_size = current_path_.poses.size();
  if (path_size < 1) {
    return;
  }

  const double end_dis_x = current_path_.poses[path_size - 1].pose.position.x - vehicle_x_rel;
  const double end_dis_y = current_path_.poses[path_size - 1].pose.position.y - vehicle_y_rel;
  const double end_distance = std::sqrt(end_dis_x * end_dis_x + end_dis_y * end_dis_y);

  // Find look-ahead point
  while (path_point_id_ < path_size - 1) {
    const double dx = current_path_.poses[path_point_id_].pose.position.x - vehicle_x_rel;
    const double dy = current_path_.poses[path_point_id_].pose.position.y - vehicle_y_rel;
    const double distance = std::sqrt(dx * dx + dy * dy);

    if (distance < look_ahead_distance_) {
      path_point_id_++;
    } else {
      break;
    }
  }

  // Calculate direction to path point
  const double path_dis_x = current_path_.poses[path_point_id_].pose.position.x - vehicle_x_rel;
  const double path_dis_y = current_path_.poses[path_point_id_].pose.position.y - vehicle_y_rel;
  const double path_distance = std::sqrt(path_dis_x * path_dis_x + path_dis_y * path_dis_y);
  const double path_direction = std::atan2(path_dis_y, path_dis_x);

  // Calculate direction difference
  double direction_diff = vehicle_yaw_ - vehicle_yaw_recorded_ - path_direction;
  if (direction_diff > M_PI) {
    direction_diff -= 2.0 * M_PI;
  } else if (direction_diff < -M_PI) {
    direction_diff += 2.0 * M_PI;
  }
  if (direction_diff > M_PI) {
    direction_diff -= 2.0 * M_PI;
  } else if (direction_diff < -M_PI) {
    direction_diff += 2.0 * M_PI;
  }

  // Calculate target speed
  double target_speed = max_speed_ * joy_speed_;

  // Check for reverse path marker (z coordinate)
  // Positive z = forward, negative z = reverse
  bool path_is_reverse = (current_path_.poses[0].pose.position.z < 0);

  // Handle two-way drive switching
  if (two_way_drive_) {
    auto current_time = this->now();
    double time_since_switch = (current_time - switch_time_).seconds();

    if (
      std::abs(direction_diff) > M_PI / 2.0 && navigate_forward_ &&
      time_since_switch > switch_time_threshold_) {
      navigate_forward_ = false;
      switch_time_ = current_time;
    } else if (
      std::abs(direction_diff) < M_PI / 2.0 && !navigate_forward_ &&
      time_since_switch > switch_time_threshold_) {
      navigate_forward_ = true;
      switch_time_ = current_time;
    }
  } else if (path_is_reverse) {
    // Force reverse mode based on path marker (for ackermann steering)
    direction_diff += M_PI;
    if (direction_diff > M_PI) {
      direction_diff -= 2.0 * M_PI;
    }
    target_speed *= -1.0;
  }

  // Apply navigation direction
  if (!navigate_forward_ && two_way_drive_) {
    direction_diff += M_PI;
    if (direction_diff > M_PI) {
      direction_diff -= 2.0 * M_PI;
    }
    target_speed *= -1.0;
  }

  // Calculate yaw rate
  if (std::abs(vehicle_speed_) < 2.0 * max_acceleration_ / 100.0) {
    vehicle_yaw_rate_ = -stop_yaw_rate_gain_ * direction_diff;
  } else {
    vehicle_yaw_rate_ = -yaw_rate_gain_ * direction_diff;
  }

  // Clamp yaw rate
  const double max_yaw_rate_rad = max_yaw_rate_ * M_PI / 180.0;
  if (vehicle_yaw_rate_ > max_yaw_rate_rad) {
    vehicle_yaw_rate_ = max_yaw_rate_rad;
  } else if (vehicle_yaw_rate_ < -max_yaw_rate_rad) {
    vehicle_yaw_rate_ = -max_yaw_rate_rad;
  }

  // Override yaw rate in manual mode or at goal
  if (target_speed == 0 && !autonomy_mode_) {
    vehicle_yaw_rate_ = max_yaw_rate_rad * joy_yaw_;
  } else if (path_size <= 1 || (path_distance < stop_distance_threshold_ && no_rotation_at_goal_)) {
    vehicle_yaw_rate_ = 0.0;
  }

  // Adjust speed based on path conditions
  if (path_size <= 1) {
    target_speed = 0.0;
  } else if (end_distance / slow_down_distance_threshold_ < joy_speed_) {
    target_speed *= end_distance / slow_down_distance_threshold_;
  }

  // Apply slow-down rates
  auto current_time = this->now();
  double time_since_slow = (current_time - slow_init_time_).seconds();

  if (time_since_slow < slow_time_1_ && slow_init_time_.nanoseconds() > 0) {
    target_speed *= slow_rate_1_;
  } else if (time_since_slow < slow_time_1_ + slow_time_2_ && slow_init_time_.nanoseconds() > 0) {
    target_speed *= slow_rate_2_;
  }

  // Accelerate/decelerate smoothly
  if (
    std::abs(direction_diff) < direction_diff_threshold_ &&
    path_distance > stop_distance_threshold_) {
    if (vehicle_speed_ < target_speed) {
      vehicle_speed_ += max_acceleration_ / 100.0;
    } else if (vehicle_speed_ > target_speed) {
      vehicle_speed_ -= max_acceleration_ / 100.0;
    }
  } else {
    if (vehicle_speed_ > 0) {
      vehicle_speed_ -= max_acceleration_ / 100.0;
    } else if (vehicle_speed_ < 0) {
      vehicle_speed_ += max_acceleration_ / 100.0;
    }
  }

  // Apply stop condition
  double time_since_stop = (current_time - stop_init_time_).seconds();
  if (time_since_stop < stop_time_ && stop_init_time_.nanoseconds() > 0) {
    vehicle_speed_ = 0.0;
    vehicle_yaw_rate_ = 0.0;
  }

  // Apply safety stop
  if (safety_stop_ >= 1) {
    vehicle_speed_ = 0.0;
  }
  if (safety_stop_ >= 2) {
    vehicle_yaw_rate_ = 0.0;
  }

  // Publish command velocity
  pub_skip_count_--;
  if (pub_skip_count_ < 0) {
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.stamp = this->now();
    cmd_vel.header.frame_id = base_frame_;

    if (std::abs(vehicle_speed_) <= max_acceleration_ / 100.0) {
      cmd_vel.twist.linear.x = 0.0;
    } else {
      cmd_vel.twist.linear.x = vehicle_speed_;
    }
    cmd_vel.twist.angular.z = vehicle_yaw_rate_;

    cmd_vel_pub_->publish(cmd_vel);
    pub_skip_count_ = pub_skip_num_;
  }
}

}  // namespace local_planner

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(local_planner::PathFollowerNode)
