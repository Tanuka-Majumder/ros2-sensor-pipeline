#ifndef MULTI_SENSOR_PIPELINE__PROCESSING_UTILS_HPP_
#define MULTI_SENSOR_PIPELINE__PROCESSING_UTILS_HPP_

#include <cstddef>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace multi_sensor_pipeline
{

sensor_msgs::msg::PointCloud2 downsamplePointCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  std::size_t point_stride);

}  // namespace multi_sensor_pipeline

#endif  // MULTI_SENSOR_PIPELINE__PROCESSING_UTILS_HPP_

