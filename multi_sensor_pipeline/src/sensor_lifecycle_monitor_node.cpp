#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "multi_sensor_interfaces/msg/pipeline_status.hpp"
#include "multi_sensor_interfaces/msg/sensor_health.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using namespace std::chrono_literals;

namespace multi_sensor_pipeline
{

class SensorLifecycleMonitor : public rclcpp_lifecycle::LifecycleNode
{
public:
  SensorLifecycleMonitor()
  : rclcpp_lifecycle::LifecycleNode("sensor_lifecycle_monitor_node")
  {
    declare_parameter<std::vector<std::string>>("required_sensors", {"camera", "lidar", "imu"});
    declare_parameter<int>("timeout_ms", 1500);
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override
  {
    required_sensors_ = get_parameter("required_sensors").as_string_array();
    timeout_ms_ = get_parameter("timeout_ms").as_int();

    status_pub_ = create_publisher<multi_sensor_interfaces::msg::PipelineStatus>(
      "/pipeline/lifecycle_status", 10);
    health_sub_ = create_subscription<multi_sensor_interfaces::msg::SensorHealth>(
      "/sensor_health", 10,
      [this](multi_sensor_interfaces::msg::SensorHealth::ConstSharedPtr msg) {
        last_seen_[msg->sensor_name] = now();
        active_[msg->sensor_name] = msg->active;
      });
    monitor_timer_ = create_wall_timer(500ms, [this]() { evaluateSensors(); });

    for (const auto & sensor : required_sensors_) {
      active_[sensor] = false;
    }

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override
  {
    status_pub_->on_activate();
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override
  {
    status_pub_->on_deactivate();
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

private:
  void evaluateSensors()
  {
    if (!status_pub_->is_activated()) {
      return;
    }

    const auto current_time = now();
    std::vector<std::string> stale_sensors;
    for (const auto & sensor : required_sensors_) {
      const auto last_seen = last_seen_.find(sensor);
      const bool missing = last_seen == last_seen_.end();
      const bool timed_out = !missing &&
        ((current_time - last_seen->second).nanoseconds() / 1000000) > timeout_ms_;
      const bool inactive = active_.find(sensor) != active_.end() && !active_[sensor];
      if (missing || timed_out || inactive) {
        stale_sensors.push_back(sensor);
      }
    }

    multi_sensor_interfaces::msg::PipelineStatus status;
    status.header.stamp = current_time;
    status.synchronized_frames = 0;
    status.dropped_frames = static_cast<std::uint32_t>(stale_sensors.size());
    status.throughput_reduction_percent = 0.0F;

    if (stale_sensors.empty()) {
      status.state = degraded_ ? "recovered" : "healthy";
      status.detail = degraded_ ?
        "all required sensors reporting after degraded state" :
        "all required sensors reporting";
      degraded_ = false;
    } else {
      status.state = "degraded";
      status.detail = buildDetail(stale_sensors);
      degraded_ = true;
    }

    status_pub_->publish(status);
  }

  std::string buildDetail(const std::vector<std::string> & sensors) const
  {
    std::ostringstream stream;
    stream << "sensor timeout or inactive state:";
    for (const auto & sensor : sensors) {
      stream << " " << sensor;
    }
    return stream.str();
  }

  int timeout_ms_{1500};
  std::vector<std::string> required_sensors_;
  bool degraded_{false};
  std::map<std::string, rclcpp::Time> last_seen_;
  std::map<std::string, bool> active_;
  rclcpp::Subscription<multi_sensor_interfaces::msg::SensorHealth>::SharedPtr health_sub_;
  rclcpp_lifecycle::LifecyclePublisher<multi_sensor_interfaces::msg::PipelineStatus>::SharedPtr
    status_pub_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
};

}  // namespace multi_sensor_pipeline

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<multi_sensor_pipeline::SensorLifecycleMonitor>();
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
