#!/usr/bin/env python3
"""
Convert standard body velocity commands into Ackermann steering commands.

订阅:
  /cmd_vel                     geometry_msgs/Twist

发布:
  /steering_controller/commands  std_msgs/Float64MultiArray
                                 顺序 [左前, 右前]，单位 rad
  /ackermann_cmd_vel             geometry_msgs/Twist
                                 交给 diff_drive_controller 驱动后轮

输入 angular.z 是标准偏航角速度（rad/s），不是转角命令：
  delta = atan(wheelbase * angular.z / linear.x)
左右前轮按 Ackermann 几何分别计算；静止时禁止原地打转。

这样任何发布 /cmd_vel 的键盘遥控节点（teleop_twist_keyboard 等）
都会带动车辆按阿克曼几何转向，不会产生原地旋转命令。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class CmdVelToAckermann(Node):

    def __init__(self):
        super().__init__('cmd_vel_to_ackermann')

        # 与实车标定尺寸及 urdf/c305_car.urdf.xacro 保持一致。
        self.wheelbase = self.declare_parameter('wheelbase', 0.82).value
        self.track_width = self.declare_parameter('track_width', 0.75).value
        self.max_steering_angle = self.declare_parameter(
            'max_steering_angle', 0.5).value
        self.max_wheel_steering_angle = self.declare_parameter(
            'max_wheel_steering_angle', 0.60).value
        # 保守的仿真默认值，可通过 ROS 参数调整。
        self.max_speed = float(self.declare_parameter('max_speed', 2.0).value)
        self.max_acceleration = float(self.declare_parameter('max_acceleration', 0.5).value)
        self.max_deceleration = float(self.declare_parameter('max_deceleration', 1.0).value)
        self.max_lateral_acceleration = float(
            self.declare_parameter('max_lateral_acceleration', 1.5).value)
        self.command_timeout = float(self.declare_parameter('command_timeout', 0.5).value)
        self.control_rate = float(self.declare_parameter('control_rate', 50.0).value)
        for name in ('wheelbase', 'track_width', 'max_speed', 'max_acceleration',
                     'max_deceleration', 'max_lateral_acceleration', 'command_timeout',
                     'control_rate', 'max_steering_angle', 'max_wheel_steering_angle'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        if max(self.max_steering_angle, self.max_wheel_steering_angle) >= math.pi / 2:
            raise ValueError('steering limits must be below pi/2')
        self.target_velocity = 0.0
        self.target_angular = 0.0
        self.velocity = 0.0
        self.last_command_time = None
        self.last_update_time = self.get_clock().now().nanoseconds
        # 是否按内外轮差角（阿克曼）分别计算左右前轮
        self.use_ackermann = self.declare_parameter('ackermann', True).value

        self.steer_pub = self.create_publisher(
            Float64MultiArray, 'steering_controller/commands', 10)
        self.drive_pub = self.create_publisher(
            Twist, 'ackermann_cmd_vel', 10)
        self.create_subscription(
            Twist, 'cmd_vel', self.on_cmd_vel, 10)

        self.create_timer(1.0 / self.control_rate, self.update_command)

        self.get_logger().info(
            'cmd_vel -> Ackermann 桥已启动: '
            f'wheelbase={self.wheelbase:.3f} m, '
            f'track={self.track_width:.3f} m, '
            f'max_steer={self.max_steering_angle:.2f} rad, '
            f'ackermann={self.use_ackermann}')

    def _clamp(self, value, limit):
        return max(-limit, min(limit, value))

    def on_cmd_vel(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.get_logger().warning('Rejected non-finite velocity command')
            self.target_velocity = self.target_angular = 0.0
            return
        self.target_velocity = self._clamp(msg.linear.x, self.max_speed)
        self.target_angular = msg.angular.z
        self.last_command_time = time.monotonic()

    def update_command(self):
        now = self.get_clock().now().nanoseconds
        # 不把暂停、跳时或长时间阻塞累计成一次大的速度跳变。
        dt = min(max((now - self.last_update_time) * 1e-9, 0.0),
                 2.0 / self.control_rate)
        self.last_update_time = now
        stale = (self.last_command_time is None or
                 time.monotonic() - self.last_command_time > self.command_timeout)
        target = 0.0 if stale else self.target_velocity
        # 换向时先减速至零，再沿反方向加速。
        if self.velocity * target < 0.0:
            target = 0.0
        limit = (self.max_acceleration if abs(target) > abs(self.velocity)
                 else self.max_deceleration)
        self.velocity += self._clamp(target - self.velocity, limit * dt)
        velocity = self.velocity
        # 保持输入指令曲率，避免起步阶段因限加速而突然打满转向。
        delta = 0.0
        if not stale and abs(self.target_velocity) > 1e-3:
            delta = math.atan(self.wheelbase * self.target_angular / self.target_velocity)
        # 同时满足中心角、内侧轮机械角及 a_y = v^2 * tan(delta) / L。
        wheel_curvature = math.tan(self.max_wheel_steering_angle) / (
            self.wheelbase + self.track_width / 2.0 * math.tan(self.max_wheel_steering_angle))
        steering_limit = min(self.max_steering_angle,
                             math.atan(self.wheelbase * wheel_curvature))
        if abs(velocity) > 1e-3:
            steering_limit = min(steering_limit, math.atan(
                self.max_lateral_acceleration * self.wheelbase / velocity ** 2))
        delta = self._clamp(delta, steering_limit)

        if self.use_ackermann and abs(delta) > 1e-4:
            # 以车体后轴中心为参考的转弯半径（带符号，左转为正）
            radius = self.wheelbase / math.tan(delta)
            delta_left = math.atan(
                self.wheelbase / (radius - self.track_width / 2.0))
            delta_right = math.atan(
                self.wheelbase / (radius + self.track_width / 2.0))
        else:
            delta_left = delta_right = delta

        steer_msg = Float64MultiArray()
        steer_msg.data = [
            self._clamp(delta_left, self.max_wheel_steering_angle),
            self._clamp(delta_right, self.max_wheel_steering_angle),
        ]
        self.steer_pub.publish(steer_msg)

        # 用前轮转角反算后轴需要的角速度，保证后轮差速与转向几何一致
        drive_msg = Twist()
        drive_msg.linear.x = velocity
        drive_msg.angular.z = velocity * math.tan(delta) / self.wheelbase
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToAckermann()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
