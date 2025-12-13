#pragma once

#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class LidarFleeNode : public rclcpp::Node
{
public:
  LidarFleeNode();

private:
  struct Parameters
  {
    std::string cloud_topic;
    std::string cmd_vel_topic;
    double safe_distance;
    double max_speed;
    double ignore_range;
    double min_z;
    double max_z;
    int sector_count;
    int min_points_per_sector;
    bool verbose;
  };

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  bool ComputeEscapeCommand(
    const sensor_msgs::msg::PointCloud2 & msg,
    geometry_msgs::msg::Twist & out_cmd);
  void DeclareParameters();
  void LogParameters() const;

  Parameters params_{};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

