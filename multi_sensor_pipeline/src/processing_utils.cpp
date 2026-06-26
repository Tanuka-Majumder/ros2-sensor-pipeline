#include "multi_sensor_pipeline/processing_utils.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace multi_sensor_pipeline
{

sensor_msgs::msg::PointCloud2 downsamplePointCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  std::size_t point_stride)
{
  if (point_stride <= 1 || input.point_step == 0 || input.width == 0) {
    return input;
  }

  sensor_msgs::msg::PointCloud2 output = input;
  output.height = 1;
  output.width = (input.width * input.height + point_stride - 1) / point_stride;
  output.row_step = output.width * input.point_step;
  output.is_dense = input.is_dense;
  output.data.clear();
  output.data.reserve(static_cast<std::size_t>(output.row_step));

  const auto total_points = static_cast<std::size_t>(input.width) * input.height;
  for (std::size_t point_index = 0; point_index < total_points; point_index += point_stride) {
    const auto byte_offset = point_index * input.point_step;
    if (byte_offset + input.point_step <= input.data.size()) {
      output.data.insert(
        output.data.end(),
        input.data.begin() + static_cast<std::ptrdiff_t>(byte_offset),
        input.data.begin() + static_cast<std::ptrdiff_t>(byte_offset + input.point_step));
    }
  }

  output.width = static_cast<std::uint32_t>(output.data.size() / input.point_step);
  output.row_step = output.width * input.point_step;
  return output;
}

}  // namespace multi_sensor_pipeline

