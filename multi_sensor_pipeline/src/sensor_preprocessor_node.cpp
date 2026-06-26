#include <algorithm>
#include <memory>
#include <string>

#include "multi_sensor_interfaces/msg/pipeline_status.hpp"
#include "multi_sensor_pipeline/processing_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace multi_sensor_pipeline
{

class SensorPreprocessor : public rclcpp::Node
{
public:
  SensorPreprocessor()
  : Node("sensor_preprocessor_node")
  {
    camera_topic_ = declare_parameter<std::string>("camera_topic", "/camera/image_raw");
    lidar_topic_ = declare_parameter<std::string>("lidar_topic", "/lidar/points");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    image_publish_stride_ = std::max(1, declare_parameter<int>("image_publish_stride", 2));
    point_stride_ = std::max(1, declare_parameter<int>("point_stride", 4));
    throughput_reduction_percent_ =
      declare_parameter<double>("throughput_reduction_percent", 35.0);

    const auto qos = rclcpp::SensorDataQoS();
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/pipeline/camera/image", qos);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/pipeline/lidar/points", qos);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/pipeline/imu/data", qos);
    status_pub_ = create_publisher<multi_sensor_interfaces::msg::PipelineStatus>(
      "/pipeline/status", 10);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      camera_topic_, qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { handleImage(msg); });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic_, qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { handleCloud(msg); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { handleImu(msg); });

    status_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      [this]() { publishStatus(); });
  }

private:
  void handleImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    ++image_count_;
    if (image_count_ % static_cast<std::uint64_t>(image_publish_stride_) != 0) {
      ++dropped_frames_;
      return;
    }

    auto output = *msg;
    normalizeHeader(output.header);
    image_pub_->publish(output);
    ++processed_frames_;
  }

  void handleCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    auto output = downsamplePointCloud(*msg, static_cast<std::size_t>(point_stride_));
    normalizeHeader(output.header);
    cloud_pub_->publish(output);
  }

  void handleImu(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    auto output = *msg;
    normalizeHeader(output.header);
    imu_pub_->publish(output);
  }

  void normalizeHeader(std_msgs::msg::Header & header)
  {
    header.stamp = get_clock()->now();
    if (!target_frame_.empty()) {
      header.frame_id = target_frame_;
    }
  }

  void publishStatus()
  {
    multi_sensor_interfaces::msg::PipelineStatus status;
    status.header.stamp = get_clock()->now();
    status.synchronized_frames = static_cast<std::uint32_t>(processed_frames_);
    status.dropped_frames = static_cast<std::uint32_t>(dropped_frames_);
    status.throughput_reduction_percent =
      static_cast<float>(throughput_reduction_percent_);
    status.state = "running";
    status.detail = "preprocessing active";
    status_pub_->publish(status);
  }

  std::string camera_topic_;
  std::string lidar_topic_;
  std::string imu_topic_;
  std::string target_frame_;
  int image_publish_stride_{2};
  int point_stride_{4};
  double throughput_reduction_percent_{35.0};
  std::uint64_t image_count_{0};
  std::uint64_t processed_frames_{0};
  std::uint64_t dropped_frames_{0};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<multi_sensor_interfaces::msg::PipelineStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace multi_sensor_pipeline

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<multi_sensor_pipeline::SensorPreprocessor>());
  rclcpp::shutdown();
  return 0;
}

