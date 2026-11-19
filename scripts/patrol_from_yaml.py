#!/usr/bin/env python3
"""Run finite Nav2 waypoint rounds from a YAML file."""

import argparse
import math
from pathlib import Path

import yaml


def load_route(filename):
    with Path(filename).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or config.get('frame_id') != 'map':
        raise ValueError('frame_id must be map')
    points = config.get('waypoints')
    if not isinstance(points, list) or not points:
        raise ValueError('waypoints must be a nonempty list')
    route = []
    for index, point in enumerate(points):
        if not isinstance(point, dict):
            raise ValueError(f'waypoint {index + 1} must be a mapping')
        values = tuple(float(point[key]) for key in ('x', 'y', 'yaw_deg'))
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f'waypoint {index + 1} contains nonfinite values')
        route.append(values)
    return route


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config')
    parser.add_argument('--rounds', type=int, default=1)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error('--rounds must be positive')
    try:
        route = load_route(args.config)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.error(str(error))
    for index, point in enumerate(route, 1):
        print(f'{index}: map x={point[0]}, y={point[1]}, yaw_deg={point[2]}')
    if args.dry_run:
        return 0

    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import FollowWaypoints
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rcl_interfaces.srv import GetParameters

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(
        'yaml_patrol', parameter_overrides=[Parameter('use_sim_time', value=True)])
    client = ActionClient(node, FollowWaypoints, '/follow_waypoints')
    pending = None
    handle = None
    try:
        params = node.create_client(GetParameters, '/waypoint_follower/get_parameters')
        if not params.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('waypoint_follower parameter service is unavailable')
        request = GetParameters.Request()
        request.names = ['stop_on_failure', 'wait_at_waypoint.enabled',
                         'wait_at_waypoint.waypoint_pause_duration']
        check = params.call_async(request)
        rclpy.spin_until_future_complete(node, check, timeout_sec=5.0)
        if not check.done() or check.result() is None:
            raise RuntimeError('Could not verify waypoint waiting configuration')
        values = check.result().values
        if not (values[0].bool_value and values[1].bool_value
                and values[2].integer_value == 5000):
            raise RuntimeError(
                'Restart Nav2 with stop_on_failure=true, wait_at_waypoint.enabled=true '
                'and wait_at_waypoint.waypoint_pause_duration=5000 before patrol')
        print('Verified: stop at each waypoint for 5 seconds; stop on failure', flush=True)
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/follow_waypoints is unavailable; start Nav2 first')
        for lap in range(args.rounds):
            goal = FollowWaypoints.Goal()
            # Map goals use latest transforms; avoid wall/simulation clock mixing.
            for x, y, yaw_deg in route:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose.position.x = x
                pose.pose.position.y = y
                yaw = math.radians(yaw_deg)
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
                goal.poses.append(pose)
            print(f'Round {lap + 1}/{args.rounds}', flush=True)
            last_index = [-1]

            def feedback(message):
                index = message.feedback.current_waypoint
                if index != last_index[0]:
                    print(f'Waypoint {index + 1}/{len(route)} active', flush=True)
                    last_index[0] = index

            pending = client.send_goal_async(goal, feedback_callback=feedback)
            rclpy.spin_until_future_complete(node, pending)
            handle = pending.result()
            if not handle.accepted:
                raise RuntimeError('Nav2 rejected the route')
            result_future = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result_future)
            result = result_future.result()
            if (result.status != GoalStatus.STATUS_SUCCEEDED
                    or result.result.missed_waypoints):
                raise RuntimeError(
                    f'Route failed: status={result.status}, '
                    f'missed={result.result.missed_waypoints}')
            handle = None
            pending = None
        print('Patrol completed')
        return 0
    except KeyboardInterrupt:
        # Finish a pending acceptance handshake before cancelling our own goal.
        if rclpy.ok():
            if handle is None and pending is not None:
                rclpy.spin_until_future_complete(node, pending, timeout_sec=3.0)
                if pending.done():
                    handle = pending.result()
            if handle is not None and handle.accepted:
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)
                print('Cancel response received' if cancel.done()
                      else 'Cancel unconfirmed; use RViz Cancel')
            else:
                print('No accepted goal confirmed; check RViz before leaving')
        return 130
    except RuntimeError as error:
        print(error)
        return 1
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
