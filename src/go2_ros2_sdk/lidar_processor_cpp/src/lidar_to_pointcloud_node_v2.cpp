// PATCH v2: Pipeline BEST_EFFORT puro (SensorDataQoS ponta-a-ponta)
#include "lidar_processor_cpp/lidar_to_pointcloud_node.hpp"
#include <algorithm>
#include <chrono>

namespace lidar_processor_cpp
{

PointCloudAggregator::PointCloudAggregator(const LidarConfig& config)
  : config_(config), points_changed_(false) {}

void PointCloudAggregator::addPoints(const std::vector<Point3D>& new_points)
{
  std::lock_guard<std::mutex> lock(points_mutex_);
  for (const auto& point : new_points) {
    Point3D rounded_point(
      std::round(point.x * 1000.0f) / 1000.0f,
      std::round(point.y * 1000.0f) / 1000.0f,
      std::round(point.z * 1000.0f) / 1000.0f
    );
    points_.insert(rounded_point);
  }
  if (static_cast<int>(points_.size()) > config_.max_points) {
    std::vector<Point3D> points_vector(points_.begin(), points_.end());
    std::sort(points_vector.begin(), points_vector.end(),
      [](const Point3D& a, const Point3D& b) {
        float dist_a = a.x * a.x + a.y * a.y + a.z * a.z;
        float dist_b = b.x * b.x + b.y * b.y + b.z * b.z;
        return dist_a < dist_b;
      });
    points_.clear();
    for (int i = 0; i < config_.max_points && i < static_cast<int>(points_vector.size()); ++i) {
      points_.insert(points_vector[i]);
    }
  }
  points_changed_ = true;
}

std::vector<Point3D> PointCloudAggregator::getPointsCopy() const
{
  std::lock_guard<std::mutex> lock(points_mutex_);
  return std::vector<Point3D>(points_.begin(), points_.end());
}

bool PointCloudAggregator::hasChanges() const { return points_changed_.load(); }
void PointCloudAggregator::markSaved() { points_changed_ = false; }
int PointCloudAggregator::getPointCount() const
{
  std::lock_guard<std::mutex> lock(points_mutex_);
  return static_cast<int>(points_.size());
}

LidarToPointCloudNode::LidarToPointCloudNode()
  : Node("lidar_to_pointcloud")
{
  declareParameters();
  config_ = loadConfiguration();
  aggregator_ = std::make_unique<PointCloudAggregator>(config_);
  setupSubscriptions();
  setupPublishers();
  if (config_.save_map) {
    save_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(config_.save_interval),
      std::bind(&LidarToPointCloudNode::saveMapCallback, this)
    );
  }
  logConfiguration();
}

void LidarToPointCloudNode::declareParameters()
{
  this->declare_parameter("robot_ip_lst", std::vector<std::string>{});
  this->declare_parameter("map_name", "3d_map");
  this->declare_parameter("map_save", "true");
  this->declare_parameter("save_interval", 10.0);
  this->declare_parameter("max_points", 1000000);
  this->declare_parameter("voxel_size", 0.01);
}

LidarConfig LidarToPointCloudNode::loadConfiguration()
{
  LidarConfig config;
  config.robot_ip_list = this->get_parameter("robot_ip_lst").as_string_array();
  config.map_name = this->get_parameter("map_name").as_string();
  std::string save_map_str = this->get_parameter("map_save").as_string();
  config.save_map = (save_map_str == "true");
  config.save_interval = this->get_parameter("save_interval").as_double();
  config.max_points = this->get_parameter("max_points").as_int();
  config.voxel_size = this->get_parameter("voxel_size").as_double();
  return config;
}

void LidarToPointCloudNode::setupSubscriptions()
{
  auto qos = rclcpp::SensorDataQoS();
  if (config_.robot_ip_list.size() <= 1) {
    auto subscription = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/robot0/point_cloud2", qos,
      std::bind(&LidarToPointCloudNode::lidarCallback, this, std::placeholders::_1)
    );
    subscriptions_.push_back(subscription);
  } else {
    for (size_t i = 0; i < config_.robot_ip_list.size(); ++i) {
      std::string topic = "/robot" + std::to_string(i) + "/point_cloud2";
      auto subscription = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic, qos, std::bind(&LidarToPointCloudNode::lidarCallback, this, std::placeholders::_1)
      );
      subscriptions_.push_back(subscription);
    }
  }
}

void LidarToPointCloudNode::setupPublishers()
{
  auto qos = rclcpp::SensorDataQoS();
  pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/pointcloud/aggregated", qos
  );
}

void LidarToPointCloudNode::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  try {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);
    std::vector<Point3D> points;
    points.reserve(cloud->points.size());
    for (const auto& pcl_point : cloud->points) {
      if (std::isfinite(pcl_point.x) && std::isfinite(pcl_point.y) && std::isfinite(pcl_point.z)) {
        points.emplace_back(pcl_point.x, pcl_point.y, pcl_point.z);
      }
    }
    aggregator_->addPoints(points);
    publishAggregatedPointcloud(msg->header);
  } catch (const std::exception& e) {}
}

void LidarToPointCloudNode::publishAggregatedPointcloud(const std_msgs::msg::Header& header)
{
  try {
    auto points = aggregator_->getPointsCopy();
    if (points.empty()) return;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->points.reserve(points.size());
    for (const auto& point : points) { cloud->points.emplace_back(point.x, point.y, point.z); }
    cloud->width = cloud->points.size(); cloud->height = 1; cloud->is_dense = true;
    sensor_msgs::msg::PointCloud2 pointcloud_msg;
    pcl::toROSMsg(*cloud, pointcloud_msg);
    pointcloud_msg.header = header;
    pointcloud_pub_->publish(pointcloud_msg);
  } catch (const std::exception& e) {}
}
void LidarToPointCloudNode::saveMapCallback() {}
void LidarToPointCloudNode::logConfiguration() {}
}  // namespace lidar_processor_cpp

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<lidar_processor_cpp::LidarToPointCloudNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) { return 1; }
  rclcpp::shutdown();
  return 0;
}
