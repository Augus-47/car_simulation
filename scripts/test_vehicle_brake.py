#!/usr/bin/env python3

import argparse
import math
import time

import rclpy
from car_msg.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter


class BrakeTest(Node):
    def __init__(self, speed: float, drive_seconds: float,
                 brake_seconds: float) -> None:
        super().__init__(
            'vehicle_brake_test',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        self.speed = speed
        self.drive_seconds = drive_seconds
        self.brake_seconds = brake_seconds
        self.command_pub = self.create_publisher(
            VehicleState, '/control_cmd', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)

        self.position = None
        self.linear_speed = math.inf
        self.angular_speed = math.inf

    def _on_odom(self, msg: Odometry) -> None:
        self.position = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
        )
        self.linear_speed = float(msg.twist.twist.linear.x)
        self.angular_speed = float(msg.twist.twist.angular.z)

    def _publish(self, brake: float) -> None:
        msg = VehicleState()
        msg.velocity = float(self.speed)
        msg.steering = 0.0
        msg.brake = float(brake)
        self.command_pub.publish(msg)

    def _spin_for(self, duration: float, brake: float) -> None:
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            self._publish(brake)
            rclpy.spin_once(self, timeout_sec=0.1)

    def run(self) -> bool:
        discovery_deadline = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < discovery_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.command_pub.get_subscription_count() > 0 and
                    self.position is not None):
                break
        else:
            missing = []
            if self.command_pub.get_subscription_count() == 0:
                missing.append('/control_cmd subscriber')
            if self.position is None:
                missing.append('/odom data')
            print('FAIL: missing ' + ' and '.join(missing))
            return False

        print(f'DRIVE: {self.speed:.3f} m/s for '
              f'{self.drive_seconds:.1f} wall seconds')
        self._spin_for(self.drive_seconds, brake=0.0)

        brake_position = self.position
        brake_time_ns = self.get_clock().now().nanoseconds
        print(f'BRAKE: ROS time {brake_time_ns} ns')

        stopped_since_ns = None
        stop_position = None
        stop_time_ns = None
        deadline = time.monotonic() + self.brake_seconds
        while rclpy.ok() and time.monotonic() < deadline:
            self._publish(brake=1.0)
            rclpy.spin_once(self, timeout_sec=0.1)
            now_ns = self.get_clock().now().nanoseconds
            stopped = (abs(self.linear_speed) < 0.02 and
                       abs(self.angular_speed) < 0.02)
            if stopped:
                if stopped_since_ns is None:
                    stopped_since_ns = now_ns
                if now_ns - stopped_since_ns >= 1_000_000_000:
                    stop_position = self.position
                    stop_time_ns = stopped_since_ns
                    break
            else:
                stopped_since_ns = None

        self.speed = 0.0
        self._spin_for(0.5, brake=1.0)

        if stop_position is None or stop_time_ns is None:
            print('FAIL: vehicle did not remain below the stop threshold for '
                  '1.0 simulation second')
            return False

        distance = math.hypot(
            stop_position[0] - brake_position[0],
            stop_position[1] - brake_position[1],
        )
        stop_seconds = (stop_time_ns - brake_time_ns) * 1e-9
        print(f'PASS: stop response={stop_seconds:.3f} simulation seconds, '
              f'distance={distance:.3f} m')
        return True


def main() -> int:
    parser = argparse.ArgumentParser(description='Test VehicleState braking')
    parser.add_argument('--speed', type=float, default=0.2)
    parser.add_argument('--drive-seconds', type=float, default=4.0)
    parser.add_argument('--brake-seconds', type=float, default=8.0)
    args = parser.parse_args()
    if args.speed <= 0.0 or args.drive_seconds <= 0.0 or args.brake_seconds <= 0.0:
        parser.error('all numeric arguments must be positive')

    rclpy.init()
    node = BrakeTest(args.speed, args.drive_seconds, args.brake_seconds)
    try:
        return 0 if node.run() else 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
