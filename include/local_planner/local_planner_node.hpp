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

#ifndef LOCAL_PLANNER__LOCAL_PLANNER_NODE_HPP_
#define LOCAL_PLANNER__LOCAL_PLANNER_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "example_interfaces/msg/bool.hpp"
#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pcl/filters/voxel_grid.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace local_planner
{

class LocalPlannerNode : public rclcpp::Node
{
public:
  explicit LocalPlannerNode(const rclcpp::NodeOptions & options);
  ~LocalPlannerNode() override = default;

private:
  // Callback functions
  void laserCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void terrainCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void joystickCallback(const sensor_msgs::msg::Joy::ConstSharedPtr msg);
  void goalCallback(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);
  void speedCallback(const example_interfaces::msg::Float32::ConstSharedPtr msg);
  void boundaryCallback(const geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg);
  void addedObstaclesCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void checkObstacleCallback(const example_interfaces::msg::Bool::ConstSharedPtr msg);

  // Main processing function
  void planningTimerCallback();

  // Helper functions
  void loadPathFiles();
  int readPlyHeader(FILE * file_ptr);
  void readStartPaths();
  void readPaths();
  void readPathList();
  void readCorrespondences();
  bool updateRobotPose();
  void publishFreePaths(
    double rot_angle, double min_obs_angle_cw, double min_obs_angle_ccw, double current_path_scale,
    double path_range, double relative_goal_distance);

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr laser_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joystick_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr boundary_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr added_obstacles_sub_;
  rclcpp::Subscription<example_interfaces::msg::Bool>::SharedPtr check_obstacle_sub_;

  // Publishers
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr free_paths_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planner_cloud_pub_;

  // Timer
  rclcpp::TimerBase::SharedPtr planning_timer_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Parameters
  std::string path_folder_;
  std::string base_frame_;
  std::string lidar_frame_;
  double vehicle_length_;
  double vehicle_width_;
  bool two_way_drive_;
  double laser_voxel_size_;
  double terrain_voxel_size_;
  bool use_terrain_analysis_;
  bool check_obstacle_;
  bool check_rot_obstacle_;
  double adjacent_range_;
  double obstacle_height_threshold_;
  double ground_height_threshold_;
  double cost_height_threshold_;
  double cost_score_;
  bool use_cost_;
  int point_per_path_threshold_;
  double min_relative_z_;
  double max_relative_z_;
  double max_speed_;
  double direction_weight_;
  double direction_threshold_;
  bool direction_to_vehicle_;
  double path_scale_;
  double min_path_scale_;
  double path_scale_step_;
  bool path_scale_by_speed_;
  double min_path_range_;
  double path_range_step_;
  bool path_range_by_speed_;
  bool path_crop_by_goal_;
  bool no_path_reverse_;
  bool autonomy_mode_;
  double autonomy_speed_;
  double joy_to_speed_delay_;
  double joy_to_check_obstacle_delay_;
  double goal_clear_range_;

  // State variables
  double goal_x_;
  double goal_y_;
  double joy_speed_;
  double joy_speed_raw_;
  double joy_direction_;
  rclcpp::Time joy_time_;
  rclcpp::Time last_cloud_time_;

  // Robot pose from TF
  double vehicle_x_;
  double vehicle_y_;
  double vehicle_z_;
  double vehicle_roll_;
  double vehicle_pitch_;
  double vehicle_yaw_;

  // Path data constants
  static constexpr int PATH_NUM = 343;
  static constexpr int GROUP_NUM = 7;
  static constexpr int LASER_CLOUD_STACK_NUM = 1;
  static constexpr int GRID_VOXEL_NUM_X = 161;
  static constexpr int GRID_VOXEL_NUM_Y = 451;
  static constexpr int GRID_VOXEL_NUM = GRID_VOXEL_NUM_X * GRID_VOXEL_NUM_Y;

  // Path parameters
  double grid_voxel_size_;
  double search_radius_;
  double grid_voxel_offset_x_;
  double grid_voxel_offset_y_;

  // Point clouds
  pcl::PointCloud<pcl::PointXYZI>::Ptr laser_cloud_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr laser_cloud_crop_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr laser_cloud_downsampled_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr terrain_cloud_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr terrain_cloud_crop_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr terrain_cloud_downsampled_;
  std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> laser_cloud_stack_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr planner_cloud_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr planner_cloud_crop_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr boundary_cloud_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr added_obstacles_;
  std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> start_paths_;
  std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> paths_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr free_paths_;

  // Path evaluation data
  std::vector<int> path_list_;
  std::vector<double> end_direction_path_list_;
  std::vector<int> clear_path_list_;
  std::vector<double> path_penalty_list_;
  std::vector<double> clear_path_per_group_score_;
  std::vector<std::vector<int>> correspondences_;

  // Processing flags
  bool new_laser_cloud_;
  bool new_terrain_cloud_;
  int laser_cloud_count_;

  // Filters
  pcl::VoxelGrid<pcl::PointXYZI> laser_downsample_filter_;
  pcl::VoxelGrid<pcl::PointXYZI> terrain_downsample_filter_;
};

}  // namespace local_planner

#endif  // LOCAL_PLANNER__LOCAL_PLANNER_NODE_HPP_
