from typing import List

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class ImuConditioner(Node):
    def __init__(self) -> None:
        super().__init__('imu_conditioner')

        input_topic = self.declare_parameter(
            'input_topic', '/imu/raw').value
        output_topic = self.declare_parameter(
            'output_topic', '/imu').value
        orientation_stddev = list(self.declare_parameter(
            'orientation_stddev', [0.01, 0.01, 0.02]).value)

        if len(orientation_stddev) != 3 or any(
                value < 0.0 for value in orientation_stddev):
            raise ValueError(
                'orientation_stddev must contain three non-negative values')

        self._orientation_covariance = self._diagonal_covariance(
            orientation_stddev)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = self.create_publisher(Imu, output_topic, qos)
        self._subscription = self.create_subscription(
            Imu, input_topic, self._callback, qos)

        self.get_logger().info(
            f'IMU conditioning: {input_topic} -> {output_topic}; '
            f'orientation stddev={orientation_stddev}')

    @staticmethod
    def _diagonal_covariance(stddev: List[float]) -> List[float]:
        covariance = [0.0] * 9
        covariance[0] = stddev[0] ** 2
        covariance[4] = stddev[1] ** 2
        covariance[8] = stddev[2] ** 2
        return covariance

    def _callback(self, raw: Imu) -> None:
        conditioned = Imu()
        conditioned.header = raw.header
        conditioned.orientation = raw.orientation
        conditioned.orientation_covariance = self._orientation_covariance
        conditioned.angular_velocity = raw.angular_velocity
        conditioned.angular_velocity_covariance = raw.angular_velocity_covariance
        conditioned.linear_acceleration = raw.linear_acceleration
        conditioned.linear_acceleration_covariance = (
            raw.linear_acceleration_covariance)
        self._publisher.publish(conditioned)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuConditioner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
