#!/usr/bin/env python3
"""Synchronize the simulated front camera and 3D lidar without touching auto_driving."""

from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2


class SensorSync(Node):
    def __init__(self):
        super().__init__('c305_sensor_sync')

        image_topic = self.declare_parameter(
            'image_topic', '/camera_front/image_raw').value
        points_topic = self.declare_parameter(
            'pointcloud_topic', '/rslidar_points').value
        synced_image_topic = self.declare_parameter(
            'synced_image_topic', '/sync/image').value
        synced_points_topic = self.declare_parameter(
            'synced_pointcloud_topic', '/sync/points').value
        queue_size = int(self.declare_parameter('queue_size', 20).value)
        max_interval = float(
            self.declare_parameter('max_interval_sec', 0.2).value)
        reliability = str(
            self.declare_parameter('qos_reliability', 'reliable').value)
        diagnostics_period = float(
            self.declare_parameter('diagnostics_period_sec', 5.0).value)

        if queue_size <= 0 or max_interval <= 0.0:
            raise ValueError('queue_size and max_interval_sec must be positive')

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=max(queue_size, 10),
            reliability=(
                ReliabilityPolicy.BEST_EFFORT
                if reliability.lower() == 'best_effort'
                else ReliabilityPolicy.RELIABLE
            ),
        )
        self.image_pub = self.create_publisher(Image, synced_image_topic, qos)
        self.points_pub = self.create_publisher(
            PointCloud2, synced_points_topic, qos)
        self.image_sub = Subscriber(self, Image, image_topic, qos_profile=qos)
        self.points_sub = Subscriber(
            self, PointCloud2, points_topic, qos_profile=qos)
        self.sync = ApproximateTimeSynchronizer(
            [self.image_sub, self.points_sub],
            queue_size=queue_size,
            slop=max_interval,
        )
        self.sync.registerCallback(self._callback)
        self.total_pairs = 0
        self.period_pairs = 0
        self.max_delta = 0.0
        self.sum_delta = 0.0
        self.create_timer(diagnostics_period, self._report)
        self.get_logger().info(
            f'Approximate sync ready: image={image_topic}, '
            f'points={points_topic}, queue={queue_size}, '
            f'tolerance={max_interval:.3f}s, QoS={reliability}')

    @staticmethod
    def _stamp_seconds(message):
        stamp = message.header.stamp
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _callback(self, image, points):
        delta = abs(
            self._stamp_seconds(image) - self._stamp_seconds(points))
        self.image_pub.publish(image)
        self.points_pub.publish(points)
        self.total_pairs += 1
        self.period_pairs += 1
        self.sum_delta += delta
        self.max_delta = max(self.max_delta, delta)

    def _report(self):
        if self.period_pairs == 0:
            self.get_logger().warning('No synchronized sensor pair received')
            return
        average = self.sum_delta / self.period_pairs
        self.get_logger().info(
            f'Synchronized {self.period_pairs} pairs '
            f'(total {self.total_pairs}); timestamp delta '
            f'avg={average:.4f}s max={self.max_delta:.4f}s')
        self.period_pairs = 0
        self.max_delta = 0.0
        self.sum_delta = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = SensorSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
