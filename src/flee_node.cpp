#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace
{
// Clamp a value between lower and upper bounds.
double clamp(double value, double lower, double upper)
{
  return std::max(lower, std::min(value, upper));
}
}  // namespace

class LidarFleeNode : public rclcpp::Node
{
public:
  LidarFleeNode()
  : Node("lidar_flee")
  {
    cloud_topic_ = this->declare_parameter<std::string>("cloud_topic", "/livox/lidar");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    safe_distance_ = this->declare_parameter<double>("safe_distance", 1.0);
    max_speed_ = this->declare_parameter<double>("max_speed", 0.5);
    gain_ = this->declare_parameter<double>("gain", 0.8);
    ignore_range_ = this->declare_parameter<double>("ignore_range", 0.2);
    min_z_ = this->declare_parameter<double>("min_z", -0.2);
    max_z_ = this->declare_parameter<double>("max_z", 1.0);
    sector_count_ = this->declare_parameter<int>("sector_count", 12);
    min_points_per_sector_ = this->declare_parameter<int>("min_points_per_sector", 5);
    verbose_ = this->declare_parameter<bool>("verbose", true);

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LidarFleeNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "Listening to %s and publishing escape cmd_vel on %s",
      cloud_topic_.c_str(), cmd_vel_topic_.c_str());
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // Angular binning to reduce sensitivity to single noisy returns.
    const int sector_count = std::max(3, sector_count_);
    const double sector_rad = (2.0 * M_PI) / static_cast<double>(sector_count);
    std::vector<double> min_dist(sector_count, std::numeric_limits<double>::infinity());
    std::vector<int> counts(sector_count, 0);

    for (
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x"), iter_y(*msg, "y"),
      iter_z(*msg, "z");
      iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      if (z < min_z_ || z > max_z_) {
        continue;
      }

      const double planar_dist = std::hypot(static_cast<double>(x), static_cast<double>(y));
      const double dist = std::hypot(planar_dist, static_cast<double>(z));
      if (dist < ignore_range_) {
        continue;  // ignore very near returns (e.g., dust/robot body)
      }
      const double angle = std::atan2(static_cast<double>(y), static_cast<double>(x));
      const int sector_idx =
        static_cast<int>(std::floor((angle + M_PI) / sector_rad)) % sector_count;

      min_dist[sector_idx] = std::min(min_dist[sector_idx], dist);
      counts[sector_idx] += 1;
    }

    geometry_msgs::msg::Twist cmd;

    int best_sector = -1;
    int max_count = 0;
    for (int i = 0; i < sector_count; ++i) {
      if (counts[i] > max_count) {
        max_count = counts[i];
        best_sector = i;
      }
    }

    if (best_sector < 0 || max_count < min_points_per_sector_) {
      cmd_pub_->publish(cmd);
      return;
    }

    const double nearest_in_sector = min_dist[best_sector];
    if (!std::isfinite(nearest_in_sector) || nearest_in_sector > safe_distance_) {
      cmd_pub_->publish(cmd);
      return;
    }

    // Move away from the nearest point. Speed rises as the point gets closer.
    const double occupancy_strength =
      static_cast<double>(max_count) / static_cast<double>(std::max(1, min_points_per_sector_));
    const double desired_speed = clamp(gain_ * occupancy_strength, 0.0, 1.0) * max_speed_;
    const double sector_center_angle = -M_PI + (static_cast<double>(best_sector) + 0.5) * sector_rad;
    const double escape_angle = sector_center_angle + M_PI;  // opposite direction

    cmd.linear.x = desired_speed * std::cos(escape_angle);
    cmd.linear.y = desired_speed * std::sin(escape_angle);

    if (verbose_) {
      const double escape_deg = escape_angle * 180.0 / M_PI;
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "best_sector=%d count=%d min_dist=%.2f m -> escape %.1f deg speed=%.2f m/s",
        best_sector, max_count, nearest_in_sector, escape_deg, desired_speed);
    }

    cmd_pub_->publish(cmd);
  }

  std::string cloud_topic_;
  std::string cmd_vel_topic_;
  double safe_distance_{1.0};
  double max_speed_{0.5};
  double gain_{0.8};
  double ignore_range_{0.2};
  double min_z_{-10.0};
  double max_z_{10.0};
  int sector_count_{12};
  int min_points_per_sector_{5};
  bool verbose_{false};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarFleeNode>());
  rclcpp::shutdown();
  return 0;
}
