#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"

class ObstacleHandler : public rclcpp::Node
{
public:
  ObstacleHandler()
  : Node("obstacle_handler")
  {
    this->declare_parameter<double>("stop_distance", 0.65);
    this->declare_parameter<double>("front_angle_deg", 45.0);
    this->declare_parameter<bool>("emergency_stop", true);

    stop_distance_ = this->get_parameter("stop_distance").as_double();
    front_angle_rad_ = this->get_parameter("front_angle_deg").as_double() * M_PI / 180.0;
    emergency_stop_ = this->get_parameter("emergency_stop").as_bool();

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleHandler::scan_callback, this, std::placeholders::_1));

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&ObstacleHandler::cmd_vel_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/diff_cont/cmd_vel_unstamped", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "ObstacleHandler initialized (stop_distance=%.2f m, front_angle=%.1f deg, emergency_stop=%s).",
      stop_distance_, front_angle_rad_ * 180.0 / M_PI, emergency_stop_ ? "true" : "false");
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    double min_dist = std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      // Normalize angle to [-pi, pi]
      while (angle > M_PI) {angle -= 2.0 * M_PI;}
      while (angle < -M_PI) {angle += 2.0 * M_PI;}

      if (std::abs(angle) > front_angle_rad_) {
        continue;
      }

      float r = msg->ranges[i];
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
        min_dist = std::min(min_dist, static_cast<double>(r));
      }
    }

    bool detected = min_dist < stop_distance_;
    obstacle_detected_ = detected;

    std_msgs::msg::Bool bool_msg;
    bool_msg.data = detected;
    obstacle_pub_->publish(bool_msg);

    if (detected) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Obstacle detected at %.2f m (< %.2f m)!", min_dist, stop_distance_);
      if (emergency_stop_) {
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      }
    }
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (emergency_stop_ && obstacle_detected_) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    } else {
      cmd_vel_pub_->publish(*msg);
    }
  }

  double stop_distance_{0.65};
  double front_angle_rad_{M_PI / 4.0};
  bool emergency_stop_{true};
  bool obstacle_detected_{false};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleHandler>());
  rclcpp::shutdown();
  return 0;
}
