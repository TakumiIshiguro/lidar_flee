#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "lidar_flee/flee_node.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

LidarFleeNode::LidarFleeNode()
: Node("lidar_flee")
{
  DeclareParameters();

  cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(params_.cmd_vel_topic, 10);
  cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    params_.cloud_topic, rclcpp::SensorDataQoS(),
    std::bind(&LidarFleeNode::cloudCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    this->get_logger(),
    "Listening to %s and publishing escape cmd_vel on %s",
    params_.cloud_topic.c_str(), params_.cmd_vel_topic.c_str());
  LogParameters();
}

void LidarFleeNode::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  geometry_msgs::msg::Twist cmd;
  if (ComputeEscapeCommand(*msg, cmd)) {
    cmd_pub_->publish(cmd);
  } else {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }
}

bool LidarFleeNode::ComputeEscapeCommand(
  const sensor_msgs::msg::PointCloud2 & msg,
  geometry_msgs::msg::Twist & out_cmd)
{
  // Angular binning to reduce sensitivity to single noisy returns.
  const int sector_count = std::max(3, params_.sector_count);
  const double sector_rad = (2.0 * M_PI) / static_cast<double>(sector_count);
  std::vector<double> min_dist(sector_count, std::numeric_limits<double>::infinity());
  std::vector<int> counts(sector_count, 0);

  for (
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x"), iter_y(msg, "y"),
    iter_z(msg, "z");
    iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    const float x = *iter_x;
    const float y = *iter_y;
    const float z = *iter_z;

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    if (z < params_.min_z || z > params_.max_z) {
      continue;
    }

    const double planar_dist = std::hypot(static_cast<double>(x), static_cast<double>(y));
    const double dist = std::hypot(planar_dist, static_cast<double>(z));
    if (dist < params_.ignore_range) {
      continue;  // ignore very near returns (e.g., dust/robot body)
    }
    const double angle = std::atan2(static_cast<double>(y), static_cast<double>(x));
    const int sector_idx =
      static_cast<int>(std::floor((angle + M_PI) / sector_rad)) % sector_count;

    min_dist[sector_idx] = std::min(min_dist[sector_idx], dist);
    counts[sector_idx] += 1;
  }

  int best_sector = -1;
  int max_count = 0;
  for (int i = 0; i < sector_count; ++i) {
    if (counts[i] > max_count) {
      max_count = counts[i];
      best_sector = i;
    }
  }

  if (best_sector < 0 || max_count < params_.min_points_per_sector) {
    return false;
  }

  const double nearest_in_sector = min_dist[best_sector];
  if (!std::isfinite(nearest_in_sector) || nearest_in_sector > params_.safe_distance) {
    return false;
  }

  // Move away from the most occupied sector at constant max speed.
  const double desired_speed = params_.max_speed;
  const double sector_center_angle = -M_PI + (static_cast<double>(best_sector) + 0.5) * sector_rad;
  const double escape_angle = sector_center_angle + M_PI;  // opposite direction

  out_cmd.linear.x = desired_speed * std::cos(escape_angle);
  out_cmd.linear.y = desired_speed * std::sin(escape_angle);

  if (params_.verbose) {
    const double escape_deg = escape_angle * 180.0 / M_PI;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "best_sector=%d count=%d min_dist=%.2f m -> escape %.1f deg speed=%.2f m/s",
      best_sector, max_count, nearest_in_sector, escape_deg, desired_speed);
  }

  return true;
}

void LidarFleeNode::DeclareParameters()
{
  params_.cloud_topic = this->declare_parameter<std::string>("cloud_topic", "/livox/lidar");
  params_.cmd_vel_topic = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  params_.safe_distance = this->declare_parameter<double>("safe_distance", 1.0);
  params_.max_speed = this->declare_parameter<double>("max_speed", 0.5);
  params_.ignore_range = this->declare_parameter<double>("ignore_range", 0.2);
  params_.min_z = this->declare_parameter<double>("min_z", -0.2);
  params_.max_z = this->declare_parameter<double>("max_z", 1.0);
  params_.sector_count = this->declare_parameter<int>("sector_count", 12);
  params_.min_points_per_sector = this->declare_parameter<int>("min_points_per_sector", 5);
  params_.verbose = this->declare_parameter<bool>("verbose", true);
}

void LidarFleeNode::LogParameters() const
{
  RCLCPP_INFO(
    this->get_logger(),
    "params: cloud_topic=%s cmd_vel_topic=%s safe_distance=%.2f ignore_range=%.2f "
    "max_speed=%.2f z:[%.2f, %.2f] sectors=%d min_pts_sector=%d verbose=%s",
    params_.cloud_topic.c_str(), params_.cmd_vel_topic.c_str(), params_.safe_distance,
    params_.ignore_range, params_.max_speed, params_.min_z, params_.max_z, params_.sector_count,
    params_.min_points_per_sector, params_.verbose ? "true" : "false");
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarFleeNode>());
  rclcpp::shutdown();
  return 0;
}
