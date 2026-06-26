from collections import deque

from multi_sensor_pipeline.sensor_synchronizer_node import SensorSynchronizer
from sensor_msgs.msg import Image


def make_image(sec: int, nanosec: int) -> Image:
    msg = Image()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    return msg


def test_stamp_ns_converts_ros_time_to_nanoseconds():
    msg = make_image(2, 500)

    assert SensorSynchronizer._stamp_ns(msg) == 2_000_000_500


def test_remove_deletes_matching_message_by_identity():
    first = make_image(1, 0)
    second = make_image(2, 0)
    queue = deque([first, second])

    SensorSynchronizer._remove(queue, first)

    assert list(queue) == [second]

