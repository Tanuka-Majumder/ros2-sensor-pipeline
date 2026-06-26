#!/usr/bin/env python3

import math
from typing import Dict

import rclpy
from multi_sensor_interfaces.msg import SensorHealth
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, PointCloud2, PointField


class SyntheticSensorPublisher(Node):
    def __init__(self) -> None:
        super().__init__("synthetic_sensor_publisher")
        self.camera_pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "/lidar/points", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.health_pub = self.create_publisher(SensorHealth, "/sensor_health", 10)
        self.sequence: Dict[str, int] = {"camera": 0, "lidar": 0, "imu": 0}
        self.create_timer(1.0 / 15.0, self._publish_camera)
        self.create_timer(1.0 / 10.0, self._publish_lidar)
        self.create_timer(1.0 / 50.0, self._publish_imu)

    def _publish_camera(self) -> None:
        width = 320
        height = 240
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_link"
        msg.height = height
        msg.width = width
        msg.encoding = "mono8"
        msg.is_bigendian = False
        msg.step = width
        msg.data = bytes((index + self.sequence["camera"]) % 255 for index in range(width * height))
        self.camera_pub.publish(msg)
        self._publish_health("camera", 15.0)

    def _publish_lidar(self) -> None:
        point_count = 512
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "lidar_link"
        msg.height = 1
        msg.width = point_count
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * point_count
        msg.is_dense = True
        msg.data = self._point_cloud_bytes(point_count)
        self.cloud_pub.publish(msg)
        self._publish_health("lidar", 10.0)

    def _publish_imu(self) -> None:
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        phase = self.sequence["imu"] / 20.0
        msg.angular_velocity.z = math.sin(phase) * 0.05
        msg.linear_acceleration.x = math.cos(phase) * 0.1
        msg.linear_acceleration.z = 9.81
        self.imu_pub.publish(msg)
        self._publish_health("imu", 50.0)

    def _publish_health(self, sensor_name: str, frequency_hz: float) -> None:
        self.sequence[sensor_name] += 1
        msg = SensorHealth()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.sensor_name = sensor_name
        msg.active = True
        msg.sequence = self.sequence[sensor_name]
        msg.frequency_hz = frequency_hz
        msg.status = "active"
        self.health_pub.publish(msg)

    @staticmethod
    def _point_cloud_bytes(point_count: int) -> bytes:
        import struct

        data = bytearray()
        for index in range(point_count):
            angle = index * 0.05
            radius = 5.0 + math.sin(index * 0.1)
            data.extend(struct.pack("fff", radius * math.cos(angle), radius * math.sin(angle), 0.2))
        return bytes(data)


def main() -> None:
    rclpy.init()
    node = SyntheticSensorPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

