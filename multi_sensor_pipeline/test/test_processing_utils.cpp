#include <gtest/gtest.h>

#include <cstdint>

#include "multi_sensor_pipeline/processing_utils.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

TEST(ProcessingUtils, DownsamplesPointCloudByStride)
{
  sensor_msgs::msg::PointCloud2 input;
  input.height = 1;
  input.width = 8;
  input.point_step = 4;
  input.row_step = input.width * input.point_step;
  input.data.resize(input.row_step);

  for (std::size_t index = 0; index < input.data.size(); ++index) {
    input.data[index] = static_cast<std::uint8_t>(index);
  }

  const auto output = multi_sensor_pipeline::downsamplePointCloud(input, 2);

  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.width, 4U);
  EXPECT_EQ(output.point_step, 4U);
  EXPECT_EQ(output.data.size(), 16U);
  EXPECT_EQ(output.data[0], 0U);
  EXPECT_EQ(output.data[4], 8U);
  EXPECT_EQ(output.data[8], 16U);
  EXPECT_EQ(output.data[12], 24U);
}

TEST(ProcessingUtils, KeepsPointCloudWhenStrideIsOne)
{
  sensor_msgs::msg::PointCloud2 input;
  input.height = 1;
  input.width = 2;
  input.point_step = 4;
  input.row_step = 8;
  input.data = {1, 2, 3, 4, 5, 6, 7, 8};

  const auto output = multi_sensor_pipeline::downsamplePointCloud(input, 1);

  EXPECT_EQ(output.width, input.width);
  EXPECT_EQ(output.data, input.data);
}

