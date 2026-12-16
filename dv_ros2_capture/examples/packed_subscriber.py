"""Read a packed ROS 2 event stream as NumPy arrays without Python event objects."""

import numpy as np
import rclpy
from dv_ros2_msgs.msg import PackedEvents
from rclpy.node import Node


class PackedSubscriber(Node):
    def __init__(self):
        super().__init__('numpy_packed_subscriber')
        self.subscription = self.create_subscription(PackedEvents, 'events', self.process, 100)

    def process(self, packet):
        # rclpy gives us an array of native uint32 values. This view shares its buffer.
        words = np.frombuffer(packet.words, dtype=np.uint32)
        if not words.size:
            return
        stamp = packet.header.stamp
        t = np.cumsum(words >> 21, dtype=np.int64)
        t += stamp.sec * 1_000_000 + stamp.nanosec // 1000
        x = words & 1023
        y = (words >> 10) & 1023
        positive = (words & (1 << 20)) != 0

        # Example operation on one packet. All four arrays have the same length.
        center = (x >= packet.width // 4) & (x < 3 * packet.width // 4)
        center &= (y >= packet.height // 4) & (y < 3 * packet.height // 4)
        count = np.count_nonzero(center & positive)
        self.get_logger().info(
            f'Packet ending at {t[-1]} us has {count} positive events in the center',
            throttle_duration_sec=1.0,
        )


if __name__ == '__main__':
    rclpy.init()
    node = PackedSubscriber()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
