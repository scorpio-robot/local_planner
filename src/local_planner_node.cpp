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

#include "local_planner/local_planner_node.hpp"

#include "pcl_conversions/pcl_conversions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace local_planner
{

LocalPlannerNode::LocalPlannerNode(const rclcpp::NodeOptions & options)
: Node("local_planner", options),
  goal_x_(0.0),
  goal_y_(0.0),
  joy_speed_(0.0),
  joy_speed_raw_(0.0),
  joy_direction_(0.0),
  vehicle_x_(0.0),
  vehicle_y_(0.0),
  vehicle_z_(0.0),
  vehicle_roll_(0.0),
  vehicle_pitch_(0.0),
  vehicle_yaw_(0.0),
  grid_voxel_size_(0.02),
  search_radius_(0.45),
  grid_voxel_offset_x_(3.2),
  grid_voxel_offset_y_(4.5),
  new_laser_cloud_(false),
  new_terrain_cloud_(false),
  laser_cloud_count_(0)
{
  // Declare and get parameters
  this->declare_parameter("path_folder", "");
  this->declare_parameter("base_frame", "base_link");
  this->declare_parameter("lidar_frame", "mid360");
  this->declare_parameter("vehicle_length", 0.6);
  this->declare_parameter("vehicle_width", 0.6);
  this->declare_parameter("two_way_drive", true);
  this->declare_parameter("laser_voxel_size", 0.05);
  this->declare_parameter("terrain_voxel_size", 0.2);
  this->declare_parameter("use_terrain_analysis", true);
  this->declare_parameter("check_obstacle", true);
  this->declare_parameter("check_rot_obstacle", false);
  this->declare_parameter("adjacent_range", 3.5);
  this->declare_parameter("obstacle_height_threshold", 0.2);
  this->declare_parameter("ground_height_threshold", 0.1);
  this->declare_parameter("cost_height_threshold", 0.1);
  this->declare_parameter("cost_score", 0.02);
  this->declare_parameter("use_cost", false);
  this->declare_parameter("point_per_path_threshold", 2);
  this->declare_parameter("min_relative_z", -0.5);
  this->declare_parameter("max_relative_z", 0.25);
  this->declare_parameter("max_speed", 1.0);
  this->declare_parameter("direction_weight", 0.02);
  this->declare_parameter("direction_threshold", 90.0);
  this->declare_parameter("direction_to_vehicle", false);
  this->declare_parameter("path_scale", 1.0);
  this->declare_parameter("min_path_scale", 0.75);
  this->declare_parameter("path_scale_step", 0.25);
  this->declare_parameter("path_scale_by_speed", true);
  this->declare_parameter("min_path_range", 1.0);
  this->declare_parameter("path_range_step", 0.5);
  this->declare_parameter("path_range_by_speed", true);
  this->declare_parameter("path_crop_by_goal", true);
  this->declare_parameter("no_path_reverse", true);
  this->declare_parameter("autonomy_mode", false);
  this->declare_parameter("autonomy_speed", 1.0);
  this->declare_parameter("joy_to_speed_delay", 2.0);
  this->declare_parameter("joy_to_check_obstacle_delay", 5.0);
  this->declare_parameter("goal_clear_range", 0.5);

  this->get_parameter("path_folder", path_folder_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("vehicle_length", vehicle_length_);
  this->get_parameter("vehicle_width", vehicle_width_);
  this->get_parameter("two_way_drive", two_way_drive_);
  this->get_parameter("laser_voxel_size", laser_voxel_size_);
  this->get_parameter("terrain_voxel_size", terrain_voxel_size_);
  this->get_parameter("use_terrain_analysis", use_terrain_analysis_);
  this->get_parameter("check_obstacle", check_obstacle_);
  this->get_parameter("check_rot_obstacle", check_rot_obstacle_);
  this->get_parameter("adjacent_range", adjacent_range_);
  this->get_parameter("obstacle_height_threshold", obstacle_height_threshold_);
  this->get_parameter("ground_height_threshold", ground_height_threshold_);
  this->get_parameter("cost_height_threshold", cost_height_threshold_);
  this->get_parameter("cost_score", cost_score_);
  this->get_parameter("use_cost", use_cost_);
  this->get_parameter("point_per_path_threshold", point_per_path_threshold_);
  this->get_parameter("min_relative_z", min_relative_z_);
  this->get_parameter("max_relative_z", max_relative_z_);
  this->get_parameter("max_speed", max_speed_);
  this->get_parameter("direction_weight", direction_weight_);
  this->get_parameter("direction_threshold", direction_threshold_);
  this->get_parameter("direction_to_vehicle", direction_to_vehicle_);
  this->get_parameter("path_scale", path_scale_);
  this->get_parameter("min_path_scale", min_path_scale_);
  this->get_parameter("path_scale_step", path_scale_step_);
  this->get_parameter("path_scale_by_speed", path_scale_by_speed_);
  this->get_parameter("min_path_range", min_path_range_);
  this->get_parameter("path_range_step", path_range_step_);
  this->get_parameter("path_range_by_speed", path_range_by_speed_);
  this->get_parameter("path_crop_by_goal", path_crop_by_goal_);
  this->get_parameter("no_path_reverse", no_path_reverse_);
  this->get_parameter("autonomy_mode", autonomy_mode_);
  this->get_parameter("autonomy_speed", autonomy_speed_);
  this->get_parameter("joy_to_speed_delay", joy_to_speed_delay_);
  this->get_parameter("joy_to_check_obstacle_delay", joy_to_check_obstacle_delay_);
  this->get_parameter("goal_clear_range", goal_clear_range_);

  // Initialize TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Initialize point clouds
  laser_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  laser_cloud_crop_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  laser_cloud_downsampled_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  terrain_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  terrain_cloud_crop_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  terrain_cloud_downsampled_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  planner_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  planner_cloud_crop_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  boundary_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  added_obstacles_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  free_paths_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();

  // Initialize laser cloud stack
  laser_cloud_stack_.resize(LASER_CLOUD_STACK_NUM);
  for (int i = 0; i < LASER_CLOUD_STACK_NUM; i++) {
    laser_cloud_stack_[i] = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  }

  // Initialize start paths
  start_paths_.resize(GROUP_NUM);
  for (int i = 0; i < GROUP_NUM; i++) {
    start_paths_[i] = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  }

  // Initialize paths
  paths_.resize(PATH_NUM);
  for (int i = 0; i < PATH_NUM; i++) {
    paths_[i] = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  }

  // Initialize path evaluation data
  path_list_.resize(PATH_NUM, 0);
  end_direction_path_list_.resize(PATH_NUM, 0.0);
  clear_path_list_.resize(36 * PATH_NUM, 0);
  path_penalty_list_.resize(36 * PATH_NUM, 0.0);
  clear_path_per_group_score_.resize(36 * GROUP_NUM, 0.0);
  correspondences_.resize(GRID_VOXEL_NUM);

  // Configure voxel grid filters
  laser_downsample_filter_.setLeafSize(laser_voxel_size_, laser_voxel_size_, laser_voxel_size_);
  terrain_downsample_filter_.setLeafSize(
    terrain_voxel_size_, terrain_voxel_size_, terrain_voxel_size_);

  // Initialize joy time
  joy_time_ = this->now();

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
  laser_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/registered_scan", 5,
    std::bind(&LocalPlannerNode::laserCloudCallback, this, std::placeholders::_1));

  terrain_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/terrain_map", 5,
    std::bind(&LocalPlannerNode::terrainCloudCallback, this, std::placeholders::_1));

  joystick_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "/joy", 5, std::bind(&LocalPlannerNode::joystickCallback, this, std::placeholders::_1));

  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/way_point", 5, std::bind(&LocalPlannerNode::goalCallback, this, std::placeholders::_1));

  speed_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    "/speed", 5, std::bind(&LocalPlannerNode::speedCallback, this, std::placeholders::_1));

  boundary_sub_ = this->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "/navigation_boundary", 5,
    std::bind(&LocalPlannerNode::boundaryCallback, this, std::placeholders::_1));

  added_obstacles_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/added_obstacles", 5,
    std::bind(&LocalPlannerNode::addedObstaclesCallback, this, std::placeholders::_1));

  check_obstacle_sub_ = this->create_subscription<example_interfaces::msg::Bool>(
    "/check_obstacle", 5,
    std::bind(&LocalPlannerNode::checkObstacleCallback, this, std::placeholders::_1));

  // Create publishers
  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 5);
  free_paths_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/free_paths", 2);
  planner_cloud_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("/planner_cloud_debug", 2);

  // Load path files
  RCLCPP_INFO(this->get_logger(), "Reading path files from: %s", path_folder_.c_str());
  loadPathFiles();
  RCLCPP_INFO(this->get_logger(), "Path files loaded successfully");

  // Create planning timer (100 Hz)
  planning_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&LocalPlannerNode::planningTimerCallback, this));

  RCLCPP_INFO(this->get_logger(), "LocalPlannerNode initialized successfully");
}

bool LocalPlannerNode::updateRobotPose()
{
  try {
    // Get transform from odom to base_link (robot pose in odom frame)
    auto transform_stamped = tf_buffer_->lookupTransform("odom", base_frame_, tf2::TimePointZero);

    // Extract position in odom frame
    vehicle_x_ = transform_stamped.transform.translation.x;
    vehicle_y_ = transform_stamped.transform.translation.y;
    vehicle_z_ = transform_stamped.transform.translation.z;

    // Extract orientation (RPY)
    tf2::Quaternion quat;
    tf2::fromMsg(transform_stamped.transform.rotation, quat);
    tf2::Matrix3x3 mat(quat);
    mat.getRPY(vehicle_roll_, vehicle_pitch_, vehicle_yaw_);

    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000, "Could not get transform from odom to %s: %s",
      base_frame_.c_str(), ex.what());
    return false;
  }
}

void LocalPlannerNode::laserCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (use_terrain_analysis_) {
    return;
  }

  laser_cloud_->clear();
  pcl::fromROSMsg(*msg, *laser_cloud_);

  // Update robot pose
  if (!updateRobotPose()) {
    return;
  }

  // Transform cloud from odom to base_link frame
  // Points are in odom frame, robot is at (vehicle_x_, vehicle_y_, vehicle_yaw_) in odom
  const double sin_yaw = std::sin(vehicle_yaw_);
  const double cos_yaw = std::cos(vehicle_yaw_);

  laser_cloud_crop_->clear();
  for (const auto & point : laser_cloud_->points) {
    // Transform point from odom to base_link local frame
    const double dx = point.x - vehicle_x_;
    const double dy = point.y - vehicle_y_;

    pcl::PointXYZI local_point;
    local_point.x = cos_yaw * dx + sin_yaw * dy;
    local_point.y = -sin_yaw * dx + cos_yaw * dy;
    local_point.z = point.z - vehicle_z_;
    local_point.intensity = point.intensity;

    const double distance =
      std::sqrt(local_point.x * local_point.x + local_point.y * local_point.y);

    if (distance < adjacent_range_) {
      laser_cloud_crop_->push_back(local_point);
    }
  }

  // Downsample
  laser_cloud_downsampled_->clear();
  laser_downsample_filter_.setInputCloud(laser_cloud_crop_);
  laser_downsample_filter_.filter(*laser_cloud_downsampled_);

  last_cloud_time_ = this->now();
  new_laser_cloud_ = true;
}

void LocalPlannerNode::terrainCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!use_terrain_analysis_) {
    return;
  }

  terrain_cloud_->clear();
  pcl::fromROSMsg(*msg, *terrain_cloud_);

  // Update robot pose
  if (!updateRobotPose()) {
    return;
  }

  // Transform cloud from odom to base_link frame
  const double sin_yaw = std::sin(vehicle_yaw_);
  const double cos_yaw = std::cos(vehicle_yaw_);

  terrain_cloud_crop_->clear();
  for (const auto & point : terrain_cloud_->points) {
    // Transform point from odom to base_link local frame
    const double dx = point.x - vehicle_x_;
    const double dy = point.y - vehicle_y_;

    pcl::PointXYZI local_point;
    local_point.x = cos_yaw * dx + sin_yaw * dy;
    local_point.y = -sin_yaw * dx + cos_yaw * dy;
    local_point.z = point.z - vehicle_z_;
    local_point.intensity = point.intensity;

    const double distance =
      std::sqrt(local_point.x * local_point.x + local_point.y * local_point.y);

    if (
      distance < adjacent_range_ &&
      (local_point.intensity > obstacle_height_threshold_ || use_cost_)) {
      terrain_cloud_crop_->push_back(local_point);
    }
  }

  // Downsample
  terrain_cloud_downsampled_->clear();
  terrain_downsample_filter_.setInputCloud(terrain_cloud_crop_);
  terrain_downsample_filter_.filter(*terrain_cloud_downsampled_);

  last_cloud_time_ = this->now();
  new_terrain_cloud_ = true;
}

void LocalPlannerNode::joystickCallback(const sensor_msgs::msg::Joy::ConstSharedPtr msg)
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

  // Calculate joystick direction
  if (joy_speed_ > 0) {
    joy_direction_ = std::atan2(msg->axes[3], msg->axes[4]) * 180.0 / M_PI;
    if (msg->axes[4] < 0) {
      joy_direction_ *= -1.0;
    }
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

  // Check obstacle checking button
  if (msg->axes[5] > -0.1) {
    check_obstacle_ = true;
  } else {
    check_obstacle_ = false;
  }
}

void LocalPlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg)
{
  // Goal is in map frame, store it directly
  // Will be transformed to base_link in planning callback
  goal_x_ = msg->point.x;
  goal_y_ = msg->point.y;
}

void LocalPlannerNode::speedCallback(const example_interfaces::msg::Float32::ConstSharedPtr msg)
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

void LocalPlannerNode::boundaryCallback(
  const geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg)
{
  boundary_cloud_->clear();

  int boundary_size = msg->polygon.points.size();
  if (boundary_size < 1) {
    return;
  }

  pcl::PointXYZI point1, point2;
  point2.x = msg->polygon.points[0].x;
  point2.y = msg->polygon.points[0].y;
  point2.z = msg->polygon.points[0].z;

  for (int i = 0; i < boundary_size; i++) {
    point1 = point2;
    point2.x = msg->polygon.points[i].x;
    point2.y = msg->polygon.points[i].y;
    point2.z = msg->polygon.points[i].z;

    if (point1.z == point2.z) {
      double dx = point1.x - point2.x;
      double dy = point1.y - point2.y;
      double distance = std::sqrt(dx * dx + dy * dy);

      int point_num = static_cast<int>(distance / terrain_voxel_size_) + 1;
      for (int point_id = 0; point_id < point_num; point_id++) {
        pcl::PointXYZI point;
        double ratio = static_cast<double>(point_id) / static_cast<double>(point_num);
        point.x = ratio * point1.x + (1.0 - ratio) * point2.x;
        point.y = ratio * point1.y + (1.0 - ratio) * point2.y;
        point.z = 0.0;
        point.intensity = 100.0;

        for (int j = 0; j < point_per_path_threshold_; j++) {
          boundary_cloud_->push_back(point);
        }
      }
    }
  }
}

void LocalPlannerNode::addedObstaclesCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  added_obstacles_->clear();
  pcl::fromROSMsg(*msg, *added_obstacles_);

  // Set intensity for added obstacles
  for (auto & point : added_obstacles_->points) {
    point.intensity = 200.0;
  }
}

void LocalPlannerNode::checkObstacleCallback(
  const example_interfaces::msg::Bool::ConstSharedPtr msg)
{
  auto current_time = this->now();
  double time_since_joy = (current_time - joy_time_).seconds();

  if (autonomy_mode_ && time_since_joy > joy_to_check_obstacle_delay_) {
    check_obstacle_ = msg->data;
  }
}

int LocalPlannerNode::readPlyHeader(FILE * file_ptr)
{
  char str[50];
  int val, point_num;
  std::string str_cur, str_last;

  while (str_cur != "end_header") {
    val = fscanf(file_ptr, "%s", str);
    if (val != 1) {
      RCLCPP_ERROR(this->get_logger(), "Error reading PLY header");
      throw std::runtime_error("Failed to read PLY header");
    }

    str_last = str_cur;
    str_cur = std::string(str);

    if (str_cur == "vertex" && str_last == "element") {
      val = fscanf(file_ptr, "%d", &point_num);
      if (val != 1) {
        RCLCPP_ERROR(this->get_logger(), "Error reading point count from PLY header");
        throw std::runtime_error("Failed to read point count");
      }
    }
  }

  return point_num;
}

void LocalPlannerNode::readStartPaths()
{
  std::string file_name = path_folder_ + "/startPaths.ply";

  FILE * file_ptr = fopen(file_name.c_str(), "r");
  if (file_ptr == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open file: %s", file_name.c_str());
    throw std::runtime_error("Failed to open startPaths.ply");
  }

  int point_num = readPlyHeader(file_ptr);

  pcl::PointXYZ point;
  int group_id;
  for (int i = 0; i < point_num; i++) {
    if (fscanf(file_ptr, "%f %f %f %d", &point.x, &point.y, &point.z, &group_id) != 4) {
      RCLCPP_ERROR(this->get_logger(), "Error reading startPaths data at point %d", i);
      fclose(file_ptr);
      throw std::runtime_error("Failed to read startPaths data");
    }

    if (group_id >= 0 && group_id < GROUP_NUM) {
      start_paths_[group_id]->push_back(point);
    }
  }

  fclose(file_ptr);
  RCLCPP_INFO(this->get_logger(), "Loaded %d points for start paths", point_num);
}

void LocalPlannerNode::readPaths()
{
  std::string file_name = path_folder_ + "/paths.ply";

  FILE * file_ptr = fopen(file_name.c_str(), "r");
  if (file_ptr == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open file: %s", file_name.c_str());
    throw std::runtime_error("Failed to open paths.ply");
  }

  int point_num = readPlyHeader(file_ptr);

  pcl::PointXYZI point;
  int path_id;
  int point_skip_num = 30;
  int point_skip_count = 0;

  for (int i = 0; i < point_num; i++) {
    if (
      fscanf(
        file_ptr, "%f %f %f %d %f", &point.x, &point.y, &point.z, &path_id, &point.intensity) !=
      5) {
      RCLCPP_ERROR(this->get_logger(), "Error reading paths data at point %d", i);
      fclose(file_ptr);
      throw std::runtime_error("Failed to read paths data");
    }

    if (path_id >= 0 && path_id < PATH_NUM) {
      point_skip_count++;
      if (point_skip_count > point_skip_num) {
        paths_[path_id]->push_back(point);
        point_skip_count = 0;
      }
    }
  }

  fclose(file_ptr);
  RCLCPP_INFO(this->get_logger(), "Loaded paths from %d points", point_num);
}

void LocalPlannerNode::readPathList()
{
  std::string file_name = path_folder_ + "/pathList.ply";

  FILE * file_ptr = fopen(file_name.c_str(), "r");
  if (file_ptr == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open file: %s", file_name.c_str());
    throw std::runtime_error("Failed to open pathList.ply");
  }

  int header_path_num = readPlyHeader(file_ptr);
  if (header_path_num != PATH_NUM) {
    RCLCPP_ERROR(
      this->get_logger(), "Incorrect path number in pathList.ply: expected %d, got %d", PATH_NUM,
      header_path_num);
    fclose(file_ptr);
    throw std::runtime_error("Path number mismatch");
  }

  float end_x, end_y, end_z;
  int path_id, group_id;

  for (int i = 0; i < PATH_NUM; i++) {
    if (fscanf(file_ptr, "%f %f %f %d %d", &end_x, &end_y, &end_z, &path_id, &group_id) != 5) {
      RCLCPP_ERROR(this->get_logger(), "Error reading pathList data at index %d", i);
      fclose(file_ptr);
      throw std::runtime_error("Failed to read pathList data");
    }

    if (path_id >= 0 && path_id < PATH_NUM && group_id >= 0 && group_id < GROUP_NUM) {
      path_list_[path_id] = group_id;
      end_direction_path_list_[path_id] = 2.0 * std::atan2(end_y, end_x) * 180.0 / M_PI;
    }
  }

  fclose(file_ptr);
  RCLCPP_INFO(this->get_logger(), "Loaded path list with %d paths", PATH_NUM);
}

void LocalPlannerNode::readCorrespondences()
{
  std::string file_name = path_folder_ + "/correspondences.txt";

  FILE * file_ptr = fopen(file_name.c_str(), "r");
  if (file_ptr == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open file: %s", file_name.c_str());
    throw std::runtime_error("Failed to open correspondences.txt");
  }

  for (int i = 0; i < GRID_VOXEL_NUM; i++) {
    int grid_voxel_id;
    if (fscanf(file_ptr, "%d", &grid_voxel_id) != 1) {
      RCLCPP_ERROR(this->get_logger(), "Error reading grid voxel ID at index %d", i);
      fclose(file_ptr);
      throw std::runtime_error("Failed to read correspondences");
    }

    while (true) {
      int path_id;
      if (fscanf(file_ptr, "%d", &path_id) != 1) {
        RCLCPP_ERROR(this->get_logger(), "Error reading path ID for grid voxel %d", i);
        fclose(file_ptr);
        throw std::runtime_error("Failed to read correspondences");
      }

      if (path_id == -1) {
        break;
      }

      if (
        grid_voxel_id >= 0 && grid_voxel_id < GRID_VOXEL_NUM && path_id >= 0 &&
        path_id < PATH_NUM) {
        correspondences_[grid_voxel_id].push_back(path_id);
      }
    }
  }

  fclose(file_ptr);
  RCLCPP_INFO(this->get_logger(), "Loaded correspondences for %d grid voxels", GRID_VOXEL_NUM);
}

void LocalPlannerNode::loadPathFiles()
{
  try {
    readStartPaths();
    readPaths();
    readPathList();
    readCorrespondences();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(this->get_logger(), "Failed to load path files: %s", e.what());
    throw;
  }
}

void LocalPlannerNode::planningTimerCallback()
{
  // Check if we have new cloud data
  if (!new_laser_cloud_ && !new_terrain_cloud_) {
    return;
  }

  // Update robot pose
  if (!updateRobotPose()) {
    return;
  }

  // Process new cloud data
  if (new_laser_cloud_) {
    new_laser_cloud_ = false;

    // Update laser cloud stack
    laser_cloud_stack_[laser_cloud_count_]->clear();
    *laser_cloud_stack_[laser_cloud_count_] = *laser_cloud_downsampled_;
    laser_cloud_count_ = (laser_cloud_count_ + 1) % LASER_CLOUD_STACK_NUM;

    // Merge laser cloud stack
    planner_cloud_->clear();
    for (int i = 0; i < LASER_CLOUD_STACK_NUM; i++) {
      *planner_cloud_ += *laser_cloud_stack_[i];
    }
  }

  if (new_terrain_cloud_) {
    new_terrain_cloud_ = false;

    planner_cloud_->clear();
    *planner_cloud_ = *terrain_cloud_downsampled_;
  }

  // Transform planner cloud to vehicle frame
  // Note: planner_cloud_ is already in base_link frame from callbacks
  planner_cloud_crop_->clear();
  for (const auto & point : planner_cloud_->points) {
    const double distance = std::sqrt(point.x * point.x + point.y * point.y);
    if (
      distance < adjacent_range_ &&
      ((point.z > min_relative_z_ && point.z < max_relative_z_) || use_terrain_analysis_)) {
      planner_cloud_crop_->push_back(point);
    }
  }

  // Add boundary cloud to planner cloud (needs transformation from odom to base_link)
  const double sin_yaw = std::sin(vehicle_yaw_);
  const double cos_yaw = std::cos(vehicle_yaw_);

  for (const auto & p : boundary_cloud_->points) {
    const double dx = p.x - vehicle_x_;
    const double dy = p.y - vehicle_y_;

    pcl::PointXYZI point;
    point.x = dx * cos_yaw + dy * sin_yaw;
    point.y = -dx * sin_yaw + dy * cos_yaw;
    point.z = p.z;
    point.intensity = p.intensity;

    const double distance = std::sqrt(point.x * point.x + point.y * point.y);
    if (distance < adjacent_range_) {
      planner_cloud_crop_->push_back(point);
    }
  }

  // Add added obstacles to planner cloud (needs transformation from odom to base_link)
  for (const auto & p : added_obstacles_->points) {
    const double dx = p.x - vehicle_x_;
    const double dy = p.y - vehicle_y_;

    pcl::PointXYZI point;
    point.x = dx * cos_yaw + dy * sin_yaw;
    point.y = -dx * sin_yaw + dy * cos_yaw;
    point.z = p.z;
    point.intensity = p.intensity;

    const double distance = std::sqrt(point.x * point.x + point.y * point.y);
    if (distance < adjacent_range_) {
      planner_cloud_crop_->push_back(point);
    }
  }

  // Calculate path range and relative goal distance
  double path_range = adjacent_range_;
  if (path_range_by_speed_) {
    path_range = adjacent_range_ * joy_speed_;
  }
  if (path_range < min_path_range_) {
    path_range = min_path_range_;
  }

  double relative_goal_distance = adjacent_range_;
  double relative_goal_x = 0.0;
  double relative_goal_y = 0.0;

  // Calculate relative goal position in autonomy mode
  if (autonomy_mode_) {
    // Transform goal from map frame to base_link frame using TF
    try {
      geometry_msgs::msg::PointStamped goal_map;
      goal_map.header.frame_id = "odom";
      goal_map.header.stamp = this->now();
      goal_map.point.x = goal_x_;
      goal_map.point.y = goal_y_;
      goal_map.point.z = 0.0;

      geometry_msgs::msg::PointStamped goal_base;
      tf_buffer_->transform(goal_map, goal_base, base_frame_, tf2::durationFromSec(0.1));

      relative_goal_x = goal_base.point.x;
      relative_goal_y = goal_base.point.y;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000, "Could not transform goal from map to %s: %s",
        base_frame_.c_str(), ex.what());
      // Use fallback: assume goal is far away
      relative_goal_x = adjacent_range_;
      relative_goal_y = 0.0;
    }

    relative_goal_distance =
      std::sqrt(relative_goal_x * relative_goal_x + relative_goal_y * relative_goal_y);
    joy_direction_ = std::atan2(relative_goal_y, relative_goal_x) * 180.0 / M_PI;

    if (!two_way_drive_) {
      if (joy_direction_ > 90.0) {
        joy_direction_ = 90.0;
      } else if (joy_direction_ < -90.0) {
        joy_direction_ = -90.0;
      }
    }
  }

  // Path planning loop with scale and range adjustment
  bool path_found = false;
  double current_path_scale = path_scale_;
  if (path_scale_by_speed_) {
    current_path_scale = path_scale_ * joy_speed_;
  }
  if (current_path_scale < min_path_scale_) {
    current_path_scale = min_path_scale_;
  }

  const double default_path_scale = path_scale_;
  const double path_scale_init = current_path_scale;
  const double path_range_init = path_range;
  bool is_reverse = false;

  // Main path planning loop
  while (current_path_scale >= min_path_scale_ && path_range >= min_path_range_) {
    // Adjust goal direction for reverse mode
    double relative_goal_distance_adjusted = relative_goal_distance;
    double joy_direction_adjusted = joy_direction_;

    if (is_reverse) {
      relative_goal_distance_adjusted = adjacent_range_;  // Ignore far goals when reversing
      joy_direction_adjusted += 180.0;
      if (joy_direction_adjusted > 180.0) {
        joy_direction_adjusted -= 360.0;
      }
    }
    // Reset path evaluation arrays
    std::fill(clear_path_list_.begin(), clear_path_list_.end(), 0);
    std::fill(path_penalty_list_.begin(), path_penalty_list_.end(), 0.0);
    std::fill(clear_path_per_group_score_.begin(), clear_path_per_group_score_.end(), 0.0);

    // Calculate rotation obstacle angles
    double min_obs_angle_cw = -180.0;
    double min_obs_angle_ccw = 180.0;
    const double diameter = std::sqrt(
      vehicle_length_ / 2.0 * vehicle_length_ / 2.0 + vehicle_width_ / 2.0 * vehicle_width_ / 2.0);
    const double angle_offset = std::atan2(vehicle_width_, vehicle_length_) * 180.0 / M_PI;

    // Process each point in the planner cloud
    for (const auto & point : planner_cloud_crop_->points) {
      const double x = point.x / current_path_scale;
      const double y = point.y / current_path_scale;
      const double height = point.intensity;
      const double distance = std::sqrt(x * x + y * y);

      // Check if point is within path range and goal range
      const bool within_range =
        distance < path_range / current_path_scale &&
        (distance <= (relative_goal_distance_adjusted + goal_clear_range_) / current_path_scale ||
         !path_crop_by_goal_) &&
        check_obstacle_;

      if (within_range) {
        // Check all rotation directions (36 directions, 10 degrees each)
        for (int rot_dir = 0; rot_dir < 36; rot_dir++) {
          const double rot_angle = (10.0 * rot_dir - 180.0) * M_PI / 180.0;
          double angle_diff = std::abs(joy_direction_adjusted - (10.0 * rot_dir - 180.0));
          if (angle_diff > 180.0) {
            angle_diff = 360.0 - angle_diff;
          }

          // Skip if direction is outside threshold
          const bool skip_direction =
            (angle_diff > direction_threshold_ && !direction_to_vehicle_) ||
            (std::abs(10.0 * rot_dir - 180.0) > direction_threshold_ &&
             std::abs(joy_direction_adjusted) <= 90.0 && direction_to_vehicle_) ||
            ((10.0 * rot_dir > direction_threshold_ &&
              360.0 - 10.0 * rot_dir > direction_threshold_) &&
             std::abs(joy_direction_adjusted) > 90.0 && direction_to_vehicle_);

          if (skip_direction) {
            continue;
          }

          // Rotate point
          const double x2 = std::cos(rot_angle) * x + std::sin(rot_angle) * y;
          const double y2 = -std::sin(rot_angle) * x + std::cos(rot_angle) * y;

          // Calculate grid voxel index
          const double scale_y = x2 / grid_voxel_offset_x_ + search_radius_ / grid_voxel_offset_y_ *
                                                               (grid_voxel_offset_x_ - x2) /
                                                               grid_voxel_offset_x_;

          const int ind_x = static_cast<int>(
            (grid_voxel_offset_x_ + grid_voxel_size_ / 2.0 - x2) / grid_voxel_size_);
          const int ind_y = static_cast<int>(
            (grid_voxel_offset_y_ + grid_voxel_size_ / 2.0 - y2 / scale_y) / grid_voxel_size_);

          if (ind_x >= 0 && ind_x < GRID_VOXEL_NUM_X && ind_y >= 0 && ind_y < GRID_VOXEL_NUM_Y) {
            const int voxel_index = GRID_VOXEL_NUM_Y * ind_x + ind_y;
            const auto & blocked_paths = correspondences_[voxel_index];

            // Mark blocked paths
            for (const int path_id : blocked_paths) {
              const int list_index = PATH_NUM * rot_dir + path_id;

              if (height > obstacle_height_threshold_ || !use_terrain_analysis_) {
                clear_path_list_[list_index]++;
              } else {
                if (path_penalty_list_[list_index] < height && height > ground_height_threshold_) {
                  path_penalty_list_[list_index] = height;
                }
              }
            }
          }
        }
      }

      // Check for rotation obstacles
      const bool is_rotation_obstacle =
        distance < diameter / current_path_scale &&
        (std::abs(x) > vehicle_length_ / current_path_scale / 2.0 ||
         std::abs(y) > vehicle_width_ / current_path_scale / 2.0) &&
        (height > obstacle_height_threshold_ || !use_terrain_analysis_) && check_rot_obstacle_;

      if (is_rotation_obstacle) {
        const double angle_obs = std::atan2(y, x) * 180.0 / M_PI;
        if (angle_obs > 0) {
          if (min_obs_angle_ccw > angle_obs - angle_offset) {
            min_obs_angle_ccw = angle_obs - angle_offset;
          }
          if (min_obs_angle_cw < angle_obs + angle_offset - 180.0) {
            min_obs_angle_cw = angle_obs + angle_offset - 180.0;
          }
        } else {
          if (min_obs_angle_cw < angle_obs + angle_offset) {
            min_obs_angle_cw = angle_obs + angle_offset;
          }
          if (min_obs_angle_ccw > 180.0 + angle_obs - angle_offset) {
            min_obs_angle_ccw = 180.0 + angle_obs - angle_offset;
          }
        }
      }
    }

    // Clamp rotation obstacle angles
    if (min_obs_angle_cw > 0) {
      min_obs_angle_cw = 0;
    }
    if (min_obs_angle_ccw < 0) {
      min_obs_angle_ccw = 0;
    }

    // Calculate path scores
    for (int i = 0; i < 36 * PATH_NUM; i++) {
      const int rot_dir = i / PATH_NUM;
      double angle_diff = std::abs(joy_direction_adjusted - (10.0 * rot_dir - 180.0));
      if (angle_diff > 180.0) {
        angle_diff = 360.0 - angle_diff;
      }

      // Skip if direction is outside threshold
      const bool skip_direction =
        (angle_diff > direction_threshold_ && !direction_to_vehicle_) ||
        (std::abs(10.0 * rot_dir - 180.0) > direction_threshold_ &&
         std::abs(joy_direction_adjusted) <= 90.0 && direction_to_vehicle_) ||
        ((10.0 * rot_dir > direction_threshold_ && 360.0 - 10.0 * rot_dir > direction_threshold_) &&
         std::abs(joy_direction_adjusted) > 90.0 && direction_to_vehicle_);

      if (skip_direction) {
        continue;
      }

      // Calculate score for clear paths
      if (clear_path_list_[i] < point_per_path_threshold_) {
        double penalty_score = 1.0 - path_penalty_list_[i] / cost_height_threshold_;
        if (penalty_score < cost_score_) {
          penalty_score = cost_score_;
        }

        double dir_diff = std::abs(
          joy_direction_adjusted - end_direction_path_list_[i % PATH_NUM] -
          (10.0 * rot_dir - 180.0));
        if (dir_diff > 360.0) {
          dir_diff -= 360.0;
        }
        if (dir_diff > 180.0) {
          dir_diff = 360.0 - dir_diff;
        }

        double rot_dir_weight;
        if (rot_dir < 18) {
          rot_dir_weight = std::abs(std::abs(rot_dir - 9) + 1);
        } else {
          rot_dir_weight = std::abs(std::abs(rot_dir - 27) + 1);
        }

        const double score = (1.0 - std::sqrt(std::sqrt(direction_weight_ * dir_diff))) *
                             rot_dir_weight * rot_dir_weight * rot_dir_weight * rot_dir_weight *
                             penalty_score;

        if (score > 0) {
          const int group_index = GROUP_NUM * rot_dir + path_list_[i % PATH_NUM];
          clear_path_per_group_score_[group_index] += score;
        }
      }
    }

    // Find best path group
    double max_score = 0.0;
    int selected_group_id = -1;

    for (int i = 0; i < 36 * GROUP_NUM; i++) {
      const int rot_dir = i / GROUP_NUM;
      const double rot_angle = (10.0 * rot_dir - 180.0) * M_PI / 180.0;
      double rot_deg = 10.0 * rot_dir;
      if (rot_deg > 180.0) {
        rot_deg -= 360.0;
      }

      const bool rotation_allowed =
        ((rot_angle * 180.0 / M_PI > min_obs_angle_cw &&
          rot_angle * 180.0 / M_PI < min_obs_angle_ccw) ||
         (rot_deg > min_obs_angle_cw && rot_deg < min_obs_angle_ccw && two_way_drive_) ||
         !check_rot_obstacle_);

      if (max_score < clear_path_per_group_score_[i] && rotation_allowed) {
        max_score = clear_path_per_group_score_[i];
        selected_group_id = i;
      }
    }

    // If path found, publish it
    if (selected_group_id >= 0) {
      const int rot_dir = selected_group_id / GROUP_NUM;
      const double rot_angle = (10.0 * rot_dir - 180.0) * M_PI / 180.0;
      const double cos_rot = std::cos(rot_angle);
      const double sin_rot = std::sin(rot_angle);

      selected_group_id = selected_group_id % GROUP_NUM;
      const int path_length = start_paths_[selected_group_id]->points.size();

      nav_msgs::msg::Path path_msg;
      path_msg.poses.resize(path_length);

      for (int i = 0; i < path_length; i++) {
        const auto & pt = start_paths_[selected_group_id]->points[i];
        const double distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);

        if (
          distance <= path_range / current_path_scale &&
          distance <= relative_goal_distance_adjusted / current_path_scale) {
          path_msg.poses[i].pose.position.x =
            current_path_scale * (cos_rot * pt.x - sin_rot * pt.y);
          path_msg.poses[i].pose.position.y =
            current_path_scale * (sin_rot * pt.x + cos_rot * pt.y);
          // Use z coordinate to mark forward/reverse: positive=forward, negative=reverse
          if (is_reverse) {
            path_msg.poses[i].pose.position.z = -0.001;
          } else {
            path_msg.poses[i].pose.position.z = 0.001;
          }
        } else {
          path_msg.poses.resize(i);
          break;
        }
      }

      path_msg.header.stamp = this->now();
      path_msg.header.frame_id = base_frame_;
      path_pub_->publish(path_msg);

      // Continue to free paths visualization...
      path_found = true;

      // Publish free paths for visualization
      publishFreePaths(
        rot_angle, min_obs_angle_cw, min_obs_angle_ccw, current_path_scale, path_range,
        relative_goal_distance_adjusted);

      break;  // Path found, exit loop
    }

    // If no path found, adjust scale or range
    if (selected_group_id < 0) {
      if (current_path_scale >= min_path_scale_ + path_scale_step_) {
        current_path_scale -= path_scale_step_;
        path_range = adjacent_range_ * current_path_scale / default_path_scale;
      } else if (
        path_range >= min_path_range_ + path_range_step_ || is_reverse || !no_path_reverse_) {
        path_range -= path_range_step_;
      } else if (!is_reverse && no_path_reverse_) {
        // No forward path found, try reverse
        current_path_scale = path_scale_init;
        path_range = path_range_init;
        is_reverse = true;
      }
    }
  }

  // If no path found, publish empty path
  if (!path_found) {
    nav_msgs::msg::Path path_msg;
    path_msg.poses.resize(1);
    path_msg.poses[0].pose.position.x = 0.0;
    path_msg.poses[0].pose.position.y = 0.0;
    path_msg.poses[0].pose.position.z = 0.0;
    path_msg.header.stamp = this->now();
    path_msg.header.frame_id = base_frame_;
    path_pub_->publish(path_msg);

    // Publish empty free paths
    sensor_msgs::msg::PointCloud2 free_paths_msg;
    pcl::toROSMsg(*free_paths_, free_paths_msg);
    free_paths_msg.header.stamp = this->now();
    free_paths_msg.header.frame_id = base_frame_;
    free_paths_pub_->publish(free_paths_msg);
  }

  // Publish debug planner cloud
  sensor_msgs::msg::PointCloud2 planner_cloud_msg;
  pcl::toROSMsg(*planner_cloud_crop_, planner_cloud_msg);
  planner_cloud_msg.header.stamp = this->now();
  planner_cloud_msg.header.frame_id = base_frame_;
  planner_cloud_pub_->publish(planner_cloud_msg);
}

void LocalPlannerNode::publishFreePaths(
  double /*rot_angle*/, double min_obs_angle_cw, double min_obs_angle_ccw,
  double current_path_scale, double path_range, double relative_goal_distance)
{
  free_paths_->clear();

  // Iterate through all paths
  for (int i = 0; i < 36 * PATH_NUM; i++) {
    const int rot_dir = i / PATH_NUM;
    const double current_rot_angle = (10.0 * rot_dir - 180.0) * M_PI / 180.0;
    double rot_deg = 10.0 * rot_dir;
    if (rot_deg > 180.0) {
      rot_deg -= 360.0;
    }

    double angle_diff = std::abs(joy_direction_ - (10.0 * rot_dir - 180.0));
    if (angle_diff > 180.0) {
      angle_diff = 360.0 - angle_diff;
    }

    // Skip if direction is outside threshold or rotation not allowed
    const bool skip_direction =
      (angle_diff > direction_threshold_ && !direction_to_vehicle_) ||
      (std::abs(10.0 * rot_dir - 180.0) > direction_threshold_ &&
       std::abs(joy_direction_) <= 90.0 && direction_to_vehicle_) ||
      ((10.0 * rot_dir > direction_threshold_ && 360.0 - 10.0 * rot_dir > direction_threshold_) &&
       std::abs(joy_direction_) > 90.0 && direction_to_vehicle_);

    const bool rotation_allowed =
      ((current_rot_angle * 180.0 / M_PI > min_obs_angle_cw &&
        current_rot_angle * 180.0 / M_PI < min_obs_angle_ccw) ||
       (rot_deg > min_obs_angle_cw && rot_deg < min_obs_angle_ccw && two_way_drive_) ||
       !check_rot_obstacle_);

    if (skip_direction || !rotation_allowed) {
      continue;
    }

    // Add clear paths to visualization
    if (clear_path_list_[i] < point_per_path_threshold_) {
      const int path_id = i % PATH_NUM;
      const double path_cos = std::cos(current_rot_angle);
      const double path_sin = std::sin(current_rot_angle);

      for (const auto & pt : paths_[path_id]->points) {
        const double distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);

        if (
          distance <= path_range / current_path_scale &&
          (distance <= (relative_goal_distance + goal_clear_range_) / current_path_scale ||
           !path_crop_by_goal_)) {
          pcl::PointXYZI point;
          point.x = current_path_scale * (path_cos * pt.x - path_sin * pt.y);
          point.y = current_path_scale * (path_sin * pt.x + path_cos * pt.y);
          point.z = current_path_scale * pt.z;
          point.intensity = 1.0;

          free_paths_->push_back(point);
        }
      }
    }
  }

  // Publish free paths
  sensor_msgs::msg::PointCloud2 free_paths_msg;
  pcl::toROSMsg(*free_paths_, free_paths_msg);
  free_paths_msg.header.stamp = this->now();
  free_paths_msg.header.frame_id = base_frame_;
  free_paths_pub_->publish(free_paths_msg);
}

}  // namespace local_planner

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(local_planner::LocalPlannerNode)
