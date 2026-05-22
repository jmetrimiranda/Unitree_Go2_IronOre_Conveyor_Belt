// PATCH v2: Pipeline BEST_EFFORT puro (SensorDataQoS ponta-a-ponta)
#include "lidar_processor_cpp/lidar_to_pointcloud_node.hpp"
#include <algorithm>
#include <chrono>

namespace lidar_processor_cpp {
PointCloudAggregator::PointCloudAggregator(const LidarConfig& config) : config_(config), points_changed_(false) {}
void PointCloudAggregator::addPoints(const std::vector<Point3D>& new_points) {
  std::lock_guard<std::mutex> lock(points_mutex_);
  for (const auto& point : new_points) {
    points_.insert(Point3D(std::round(point.x * 1000.0f) / 1000.0f, std::round(point.y * 1000.0f) / 1000.0f, std::round(point.z * 1000.0f) / 1000.0f));
  }
  if (static_cast<int>(points_.size()) > config_.max_points) { points_.clear(); }
  points_changed_ = true;
}
std::vector<Point3D> PointCloudAggregator::getPointsCopy() const {
  std::lock_guard<std::mutex> lock(points_mutex_);
  return std::vector<Point3D>(points_.begin(), points_.end());
}
bool PointCloudAggregator::hasChanges() const { return points_changed_.load(); }
void PointCloudAggregator::markSaved() { points_changed_ = false; }
int PointCloudAggregator::getPointCount() const { return static_cast<int>(points_.size()); }

LidarToPointCloudNode::LidarToPointCloudNode() : Node("lidar_to_pointcloud") {
  declareParameters();
  config_ = loadConfiguration();
  aggregator_ = std::make_unique<PointCloudAggregator>(config_);
  setupSubscriptions();
  setupPublishers();
}
void LidarToPointCloudNode::declareParameters() {
  this->declare_parameter("robot_ip_lst", std::vector<std::string>{});
  this->declare_parameter("map_name", "3d_map");
  this->declare_parameter("map_save", "true");
  this->declare_parameter("save_interval", 10.0);
  this->declare_parameter("max_points", 1000000);
  this->declare_parameter("voxel_size", 0.01);
}
LidarConfig LidarToPointCloudNode::loadConfiguration() {
  LidarConfig config;
  config.robot_ip_list = this->get_parameter("robot_ip_lst").as_string_array();
  config.save_map = false;
  return config;
}
void LidarToPointCloudNode::setupSubscriptions() {
  auto qos = rclcpp::SensorDataQoS();
  auto subscription = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/point_cloud2", qos, std::bind(&LidarToPointCloudNode::lidarCallback, this, std::placeholders::_1));
  subscriptions_.push_back(subscription);
}
void LidarToPointCloudNode::setupPublishers() {
  auto qos = rclcpp::SensorDataQoS(); // O SEGREDO: Publisher em Best Effort também!
  pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/pointcloud/aggregated", qos);
}
void LidarToPointCloudNode::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  try {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);
    std::vector<Point3D> points;
    points.reserve(cloud->points.size());
    for (const auto& pcl_point : cloud->points) { points.emplace_back(pcl_point.x, pcl_point.y, pcl_point.z); }
    aggregator_->addPoints(points);
    publishAggregatedPointcloud(msg->header);
  } catch (...) {}
}
void LidarToPointCloudNode::publishAggregatedPointcloud(const std_msgs::msg::Header& header) {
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
  } catch (...) {}
}
void LidarToPointCloudNode::saveMapCallback() {}
void LidarToPointCloudNode::logConfiguration() {}
}
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<lidar_processor_cpp::LidarToPointCloudNode>();
  rclcpp::spin(node);
  rclcpp::shutdown(); return 0;
}
