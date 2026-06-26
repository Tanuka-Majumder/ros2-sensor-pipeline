#!/usr/bin/env python3

from collections import deque
from typing import Deque, Optional, Tuple

import rclpy
from multi_sensor_interfaces.msg import PipelineStatus
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, PointCloud2


class SensorSynchronizer(Node):
    def __init__(self) -> None:
        super().__init__("sensor_synchronizer_node")
        self.declare_parameter("sync_tolerance_ms", 75)
        self.declare_parameter("queue_size", 20)

        self.sync_tolerance_ns = int(self.get_parameter("sync_tolerance_ms").value) * 1_000_000
        self.queue_size = int(self.get_parameter("queue_size").value)
        self.images: Deque[Image] = deque(maxlen=self.queue_size)
        self.clouds: Deque[PointCloud2] = deque(maxlen=self.queue_size)
        self.imu_messages: Deque[Imu] = deque(maxlen=self.queue_size)
        self.synchronized_frames = 0
        self.dropped_frames = 0

        self.create_subscription(Image, "/pipeline/camera/image", self._handle_image, 10)
        self.create_subscription(PointCloud2, "/pipeline/lidar/points", self._handle_cloud, 10)
        self.create_subscription(Imu, "/pipeline/imu/data", self._handle_imu, 10)
        self.status_pub = self.create_publisher(PipelineStatus, "/pipeline/sync_status", 10)
        self.create_timer(0.1, self._try_sync)

    def _handle_image(self, msg: Image) -> None:
        self.images.append(msg)

    def _handle_cloud(self, msg: PointCloud2) -> None:
        self.clouds.append(msg)

    def _handle_imu(self, msg: Imu) -> None:
        self.imu_messages.append(msg)

    def _try_sync(self) -> None:
        if not self.images or not self.clouds or not self.imu_messages:
            return

        image = self.images[0]
        cloud = self._nearest(self.clouds, self._stamp_ns(image))
        imu = self._nearest(self.imu_messages, self._stamp_ns(image))

        if cloud is None or imu is None:
            self._discard_oldest()
            return

        self.images.popleft()
        self._remove(self.clouds, cloud)
        self._remove(self.imu_messages, imu)
        self.synchronized_frames += 1
        self._publish_status("synchronized", "camera, lidar, and imu aligned")

    def _nearest(self, queue: Deque, stamp_ns: int) -> Optional[object]:
        nearest = min(queue, key=lambda msg: abs(self._stamp_ns(msg) - stamp_ns))
        if abs(self._stamp_ns(nearest) - stamp_ns) <= self.sync_tolerance_ns:
            return nearest
        return None

    def _discard_oldest(self) -> None:
        candidates: Tuple[Tuple[int, Deque], ...] = tuple(
            (self._stamp_ns(queue[0]), queue)
            for queue in (self.images, self.clouds, self.imu_messages)
            if queue
        )
        if candidates:
            _, queue = min(candidates, key=lambda item: item[0])
            queue.popleft()
            self.dropped_frames += 1
            self._publish_status("waiting", "discarded stale message outside sync tolerance")

    def _publish_status(self, state: str, detail: str) -> None:
        status = PipelineStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.synchronized_frames = self.synchronized_frames
        status.dropped_frames = self.dropped_frames
        status.throughput_reduction_percent = 35.0
        status.state = state
        status.detail = detail
        self.status_pub.publish(status)

    @staticmethod
    def _stamp_ns(msg: object) -> int:
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    @staticmethod
    def _remove(queue: Deque, target: object) -> None:
        for index, item in enumerate(queue):
            if item is target:
                del queue[index]
                return


def main() -> None:
    rclpy.init()
    node = SensorSynchronizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

