#include <map>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using json = nlohmann::json;

class NavigationBridge : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  NavigationBridge()
  : Node("navegation_bridge")
  {
    this->declare_parameter<std::string>("goal_frame", "map");
    goal_frame_ = this->get_parameter("goal_frame").as_string();

    auto mission_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    mission_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/challenge04/mission", mission_qos,
      std::bind(&NavigationBridge::mission_callback, this, std::placeholders::_1));

    commands_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/challenge04/commands", 10,
      std::bind(&NavigationBridge::commands_callback, this, std::placeholders::_1));

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10);

    initial_pose_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        if (initial_pose_count_ < 5) {
          publish_initial_pose();
          initial_pose_count_++;
        } else {
          initial_pose_timer_->cancel();
        }
      });

    RCLCPP_INFO(
      this->get_logger(), "NavigationBridge initialized (goal_frame='%s').",
      goal_frame_.c_str());
  }

private:
  struct StationCoord
  {
    double x{0.0};
    double y{0.0};
  };

  void mission_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    try {
      auto data = json::parse(msg->data);
      if (data.contains("stations") && data["stations"].is_object()) {
        stations_.clear();
        for (auto & [name, coords] : data["stations"].items()) {
          StationCoord sc;
          sc.x = coords.value("x", 0.0);
          sc.y = coords.value("y", 0.0);
          stations_[name] = sc;
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to parse mission: %s", e.what());
    }
  }

  void commands_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    try {
      auto cmd = json::parse(msg->data);
      if (cmd.value("action", "") != "navigate") {
        return;
      }
      std::string station = cmd.value("station", "");
      if (station.empty() || !stations_.count(station)) {
        RCLCPP_WARN(
          this->get_logger(), "Unknown station '%s' in navigate command.",
          station.c_str());
        return;
      }

      send_nav_goal(station, stations_[station]);
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "Failed to parse command: %s", e.what());
    }
  }

  void publish_initial_pose()
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = goal_frame_;
    msg.header.stamp = this->now();
    msg.pose.pose.position.x = 0.0;
    msg.pose.pose.position.y = 0.0;
    msg.pose.pose.orientation.w = 1.0;
    msg.pose.covariance[0] = 0.25;
    msg.pose.covariance[7] = 0.25;
    msg.pose.covariance[35] = 0.0685;
    initial_pose_pub_->publish(msg);
    RCLCPP_INFO_ONCE(this->get_logger(), "Published initial pose (0, 0) to /initialpose for AMCL.");
  }

  void send_nav_goal(const std::string & station, const StationCoord & coord)
  {
    pending_station_ = station;
    pending_coord_ = coord;

    if (!nav_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_WARN(this->get_logger(), "Nav2 navigate_to_pose not ready, retrying in 2s...");
      schedule_retry();
      return;
    }

    if (active_goal_handle_) {
      RCLCPP_INFO(this->get_logger(), "Canceling previous Nav2 goal...");
      nav_client_->async_cancel_goal(active_goal_handle_);
      active_goal_handle_.reset();
    }

    NavigateToPose::Goal goal_msg;
    goal_msg.pose.header.frame_id = goal_frame_;
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = coord.x;
    goal_msg.pose.pose.position.y = coord.y;
    goal_msg.pose.pose.position.z = 0.0;
    goal_msg.pose.pose.orientation.w = 1.0;

    RCLCPP_INFO(
      this->get_logger(), "Sending Nav2 goal to %s (x=%.2f, y=%.2f)",
      station.c_str(), coord.x, coord.y);

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback =
      [this, station](const GoalHandleNav::SharedPtr & goal_handle) {
        if (!goal_handle) {
          RCLCPP_WARN(
            this->get_logger(),
            "Nav2 goal to %s was rejected (Nav2/AMCL may still be activating). Retrying in 2s...",
            station.c_str());
          schedule_retry();
        } else {
          active_goal_handle_ = goal_handle;
          RCLCPP_INFO(this->get_logger(), "Nav2 goal to %s accepted.", station.c_str());
        }
      };

    send_goal_options.result_callback =
      [this, station](const GoalHandleNav::WrappedResult & result) {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(this->get_logger(), "Nav2 reached %s.", station.c_str());
        } else {
          RCLCPP_WARN(
            this->get_logger(), "Nav2 goal to %s ended with code %d.",
            station.c_str(), static_cast<int>(result.code));
        }
        active_goal_handle_.reset();
      };

    nav_client_->async_send_goal(goal_msg, send_goal_options);
  }

  void schedule_retry()
  {
    retry_timer_ = this->create_wall_timer(
      std::chrono::seconds(2),
      [this]() {
        retry_timer_->cancel();
        if (!pending_station_.empty()) {
          send_nav_goal(pending_station_, pending_coord_);
        }
      });
  }

  std::string goal_frame_{"map"};
  std::map<std::string, StationCoord> stations_;
  GoalHandleNav::SharedPtr active_goal_handle_;
  std::string pending_station_;
  StationCoord pending_coord_;
  int initial_pose_count_{0};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr commands_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::TimerBase::SharedPtr initial_pose_timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavigationBridge>());
  rclcpp::shutdown();
  return 0;
}
