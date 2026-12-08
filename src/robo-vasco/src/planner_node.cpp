#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;

namespace
{
struct Task
{
  std::string id;
  std::string type;
  std::string station;
  std::vector<std::string> depends_on;
  bool completed{false};
};

struct Station
{
  double x{0.0};
  double y{0.0};
};
}  // namespace

class PlannerNode : public rclcpp::Node
{
public:
  PlannerNode()
  : Node("planner_node")
  {
    this->declare_parameter<bool>("auto_start", true);
    auto_start_ = this->get_parameter("auto_start").as_bool();

    auto mission_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    mission_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/challenge04/mission", mission_qos,
      std::bind(&PlannerNode::mission_callback, this, std::placeholders::_1));

    events_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/challenge04/events", 10,
      std::bind(&PlannerNode::events_callback, this, std::placeholders::_1));

    commands_pub_ = this->create_publisher<std_msgs::msg::String>("/challenge04/commands", 10);

    start_client_ = this->create_client<std_srvs::srv::Trigger>("/challenge04/start");

    if (auto_start_) {
      start_timer_ = this->create_wall_timer(
        1000ms, std::bind(&PlannerNode::try_start_challenge, this));
    }

    RCLCPP_INFO(this->get_logger(), "PlannerNode initialized.");
  }

private:
  void try_start_challenge()
  {
    if (challenge_started_ || start_request_sent_) {
      return;
    }
    if (!start_client_->service_is_ready()) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Waiting for /challenge04/start service...");
      return;
    }

    start_request_sent_ = true;
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    start_client_->async_send_request(
      req,
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        try {
          auto resp = future.get();
          RCLCPP_INFO(
            this->get_logger(), "/challenge04/start response: success=%s, msg=%s",
            resp->success ? "true" : "false", resp->message.c_str());
          if (resp->success) {
            challenge_started_ = true;
            if (start_timer_) {
              start_timer_->cancel();
            }
          } else {
            start_request_sent_ = false;
          }
        } catch (const std::exception & e) {
          RCLCPP_ERROR(this->get_logger(), "Failed to call /challenge04/start: %s", e.what());
          start_request_sent_ = false;
        }
      });
  }

  void mission_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    try {
      auto data = json::parse(msg->data);
      parse_mission(data);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to parse /challenge04/mission: %s", e.what());
    }
  }

  void parse_mission(const json & data)
  {
    if (data.contains("stations") && data["stations"].is_object()) {
      stations_.clear();
      for (auto & [name, coords] : data["stations"].items()) {
        Station st;
        st.x = coords.value("x", 0.0);
        st.y = coords.value("y", 0.0);
        stations_[name] = st;
      }
    }

    if (data.contains("blocked_stations") && data["blocked_stations"].is_array()) {
      blocked_stations_.clear();
      for (const auto & s : data["blocked_stations"]) {
        blocked_stations_.insert(s.get<std::string>());
      }
    }

    if (data.contains("tasks") && data["tasks"].is_array()) {
      tasks_.clear();
      for (const auto & t : data["tasks"]) {
        Task task;
        task.id = t.value("id", "");
        task.type = t.value("type", "");
        task.station = t.value("station", "");
        task.completed = t.value("completed", false) || completed_tasks_.count(task.id) > 0;
        if (t.contains("depends_on") && t["depends_on"].is_array()) {
          for (const auto & dep : t["depends_on"]) {
            task.depends_on.push_back(dep.get<std::string>());
          }
        }
        if (!task.id.empty()) {
          tasks_[task.id] = task;
        }
      }
    }

    std::string reason = data.value("reason", "");
    RCLCPP_INFO(
      this->get_logger(), "Mission updated (reason='%s'): %zu tasks, %zu blocked stations.",
      reason.c_str(), tasks_.size(), blocked_stations_.size());

    if ((!blocked_stations_.empty() || reason == "dynamic_event") && !replanned_) {
      replanned_ = true;
      handle_replan();
    } else if (challenge_started_ && !plan_submitted_ && !tasks_.empty()) {
      submit_optimal_plan();
      if (!dispatch_timer_) {
        dispatch_timer_ = this->create_wall_timer(
          2000ms, [this]() {
            dispatch_timer_->cancel();
            dispatch_next_task();
          });
      }
    }
  }

  void events_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    try {
      auto ev = json::parse(msg->data);
      std::string event_type = ev.value("event", "");

      if (event_type == "STARTED") {
        challenge_started_ = true;
        if (start_timer_) {
          start_timer_->cancel();
        }
        if (!plan_submitted_ && !tasks_.empty()) {
          submit_optimal_plan();
          dispatch_next_task();
        }
      } else if (event_type == "ARRIVED") {
        std::string station = ev.value("station", "");
        RCLCPP_INFO(this->get_logger(), "Arrived at station: %s", station.c_str());
        if (!current_task_id_.empty() && tasks_.count(current_task_id_)) {
          if (tasks_[current_task_id_].station == station) {
            send_complete(current_task_id_);
            tasks_[current_task_id_].completed = true;
            completed_tasks_.insert(current_task_id_);
            current_task_id_.clear();
            dispatch_next_task();
          }
        }
      } else if (event_type == "FINISHED") {
        RCLCPP_INFO(this->get_logger(), "Challenge finished!");
        current_task_id_.clear();
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "Failed to parse event: %s", e.what());
    }
  }

  void handle_replan()
  {
    RCLCPP_WARN(this->get_logger(), "Dynamic event received! Replanning...");
    submit_optimal_plan();

    json ack;
    ack["action"] = "replan_ack";
    ack["reason"] = "Plano atualizado apos bloqueio de estacao";
    publish_command(ack);

    // If current task is blocked or no longer valid, clear it and dispatch next
    if (!current_task_id_.empty()) {
      if (!tasks_.count(current_task_id_) ||
        tasks_[current_task_id_].completed ||
        blocked_stations_.count(tasks_[current_task_id_].station))
      {
        current_task_id_.clear();
      }
    }
    dispatch_next_task();
  }

  void submit_optimal_plan()
  {
    std::vector<std::string> pending_ids;
    std::set<std::string> completed_ids;
    for (const auto & [id, t] : tasks_) {
      if (t.completed) {
        completed_ids.insert(id);
      } else {
        pending_ids.push_back(id);
      }
    }

    if (pending_ids.empty()) {
      return;
    }

    std::vector<std::string> best_order;
    double best_dist = std::numeric_limits<double>::infinity();
    std::vector<std::string> current_order;
    std::set<std::string> done = completed_ids;

    std::string start_station = "HOME";
    if (!last_station_.empty() && stations_.count(last_station_)) {
      start_station = last_station_;
    }

    search_best_order(pending_ids, done, start_station, 0.0, current_order, best_dist, best_order);

    if (best_order.empty()) {
      best_order = pending_ids;
    }

    planned_order_ = best_order;
    plan_submitted_ = true;

    json cmd;
    cmd["action"] = "submit_plan";
    cmd["task_order"] = planned_order_;
    publish_command(cmd);

    RCLCPP_INFO(this->get_logger(), "Submitted optimal plan (dist=%.2f m).", best_dist);
  }

  void search_best_order(
    const std::vector<std::string> & pending_ids,
    std::set<std::string> & done,
    const std::string & current_station,
    double current_dist,
    std::vector<std::string> & current_order,
    double & best_dist,
    std::vector<std::string> & best_order)
  {
    if (current_dist >= best_dist) {
      return;
    }
    if (current_order.size() == pending_ids.size()) {
      best_dist = current_dist;
      best_order = current_order;
      return;
    }

    for (const auto & id : pending_ids) {
      if (done.count(id)) {
        continue;
      }
      const auto & task = tasks_.at(id);
      bool deps_met = true;
      for (const auto & dep : task.depends_on) {
        if (!done.count(dep)) {
          deps_met = false;
          break;
        }
      }
      if (!deps_met) {
        continue;
      }

      double step_dist = station_distance(current_station, task.station);
      done.insert(id);
      current_order.push_back(id);
      search_best_order(
        pending_ids, done, task.station, current_dist + step_dist,
        current_order, best_dist, best_order);
      current_order.pop_back();
      done.erase(id);
    }
  }

  double station_distance(const std::string & a, const std::string & b) const
  {
    if (!stations_.count(a) || !stations_.count(b)) {
      return 0.0;
    }
    const auto & sa = stations_.at(a);
    const auto & sb = stations_.at(b);
    return std::hypot(sa.x - sb.x, sa.y - sb.y);
  }

  void dispatch_next_task()
  {
    if (!current_task_id_.empty()) {
      return;
    }

    for (const auto & id : planned_order_) {
      if (!tasks_.count(id) || tasks_[id].completed) {
        continue;
      }
      const auto & task = tasks_[id];
      if (blocked_stations_.count(task.station)) {
        continue;
      }
      bool deps_met = true;
      for (const auto & dep : task.depends_on) {
        if (tasks_.count(dep) && !tasks_.at(dep).completed) {
          deps_met = false;
          break;
        }
      }
      if (!deps_met) {
        continue;
      }

      current_task_id_ = id;
      last_station_ = task.station;
      json cmd;
      cmd["action"] = "navigate";
      cmd["station"] = task.station;
      publish_command(cmd);
      RCLCPP_INFO(
        this->get_logger(), "Dispatching task %s -> station %s",
        id.c_str(), task.station.c_str());
      return;
    }
  }

  void send_complete(const std::string & task_id)
  {
    json cmd;
    cmd["action"] = "complete";
    cmd["task_id"] = task_id;
    publish_command(cmd);
    RCLCPP_INFO(this->get_logger(), "Completed task %s", task_id.c_str());
  }

  void publish_command(const json & cmd)
  {
    std_msgs::msg::String msg;
    msg.data = cmd.dump();
    commands_pub_->publish(msg);
  }

  bool auto_start_{true};
  bool challenge_started_{false};
  bool start_request_sent_{false};
  bool plan_submitted_{false};
  bool replanned_{false};

  std::map<std::string, Station> stations_;
  std::map<std::string, Task> tasks_;
  std::set<std::string> completed_tasks_;
  std::set<std::string> blocked_stations_;
  std::vector<std::string> planned_order_;
  std::string current_task_id_;
  std::string last_station_{"HOME"};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr events_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr commands_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::TimerBase::SharedPtr start_timer_;
  rclcpp::TimerBase::SharedPtr dispatch_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
