#!/usr/bin/env python3
"""Capture real planner paths for hopsim (run with ROS sourced, not the .venv).

For each case it starts elevation_map_publisher_node and ballistic_planner_node (no Gazebo), puts
the robot at the start on /cf_1/pose, publishes the goal, and saves the first id=400 marker and its
HopPlan to rl/paths/<name>.json: waypoints (x, y, target_apex) and each hop's planned values.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
    python3 rl/tools/make_plans.py
"""
import json
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from hopcopter_msgs.msg import HopPlan
from grid_map_msgs.msg import GridMap
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker

qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'paths')

# name: (scenario, start (x, y), goal (x, y))
CASES = {
    'flat_out': ('flat', (0.0, 0.0), (4.0, 0.0)),
    'flat_back': ('flat', (4.0, 0.0), (0.0, 0.0)),
    'low_wall_out': ('low_wall', (0.0, 0.0), (4.0, 0.0)),
    'low_wall_back': ('low_wall', (4.0, 0.0), (0.0, 0.0)),
    'stairs': ('stairs', (0.0, 0.0), (4.0, -2.0)),
    'lilypads': ('lilypads', (0.0, 0.0), (11.75, 0.0)),
}


def capture(name, scenario, start, goal, timeout=60.0):
    procs = [
        subprocess.Popen(['ros2', 'run', 'elevation_map_publisher', 'elevation_map_publisher_node',
                          '--ros-args', '-p', f'scenario:={scenario}'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(['ros2', 'run', 'ballistic_motion_planner', 'ballistic_planner_node',
                          '--ros-args', '-p', 'output.render_png:=false'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
    ]
    node = rclpy.create_node(f'make_plans_{name}')
    got = {}
    node.create_subscription(GridMap, '/elevation_map',
                             lambda m: got.__setitem__('map_max', max(m.data[0].data)), qos_map)
    node.create_subscription(Marker, '/ballistic_trajectory',
                             lambda m: got.setdefault('marker', m) if m.action == 0 and m.id == 400 else None, 10)
    node.create_subscription(HopPlan, '/ballistic_hop_plan', lambda m: got.__setitem__('plan', m), 10)
    pose_pub = node.create_publisher(PoseStamped, '/cf_1/pose', 10)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
    t0 = time.time()
    sent = 0.0
    try:
        while 'marker' not in got and time.time() - t0 < timeout:
            p = PoseStamped()
            p.header.frame_id = 'world'
            p.header.stamp = node.get_clock().now().to_msg()
            z0 = 0.8 + (2.0 if scenario in ('lilypads', 'slanted_pads') else 0.0)
            p.pose.position.x, p.pose.position.y, p.pose.position.z = start[0], start[1], z0
            p.pose.orientation.w = 1.0
            pose_pub.publish(p)
            if time.time() - t0 > 4.0 and time.time() - sent > 8.0:
                g = PoseStamped()
                g.header.frame_id = 'world'
                g.header.stamp = node.get_clock().now().to_msg()
                g.pose.position.x, g.pose.position.y = goal
                g.pose.orientation.w = 1.0
                goal_pub.publish(g)
                sent = time.time()
            rclpy.spin_once(node, timeout_sec=0.05)
        t1 = time.time()
        while 'marker' in got and time.time() - t1 < 1.0:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        for p in procs:
            p.terminate()
        for p in procs:
            p.wait(timeout=10)
        node.destroy_node()
    if 'marker' not in got:
        print(f'{name}: no plan within {timeout} s', file=sys.stderr)
        return None
    m = got['marker']
    stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    plan = got.get('plan')
    hops = []
    if plan is not None and abs(plan.header.stamp.sec + plan.header.stamp.nanosec * 1e-9 - stamp) < 1e-6:
        for h in plan.hops:
            hops.append({k: getattr(h, k) for k in ('heading', 'alpha_leg', 'v_h', 'target_apex')})
    print(f'{name}: map max elevation {got.get("map_max")}')
    out = {'name': name, 'scenario': scenario, 'start': list(start), 'goal': list(goal),
           'waypoints': [[p.x, p.y, p.z] for p in m.points], 'hops': hops}
    with open(os.path.join(OUT, f'{name}.json'), 'w') as f:
        json.dump(out, f, indent=1)
    print(f'{name}: {len(m.points)} waypoints: '
          + ' -> '.join(f'({p.x:.2f},{p.y:.2f},{p.z:.2f})' for p in m.points))
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    names = sys.argv[1:] or list(CASES)
    if len(names) > 1:
        # One process and one ROS domain per case: a previous case's map publisher (its map is
        # transient_local) must not reach the next case's planner
        for i, n in enumerate(names):
            env = dict(os.environ, ROS_DOMAIN_ID=str(60 + i))
            subprocess.run([sys.executable, os.path.abspath(__file__), n], env=env, check=False)
        return
    rclpy.init()
    capture(names[0], *CASES[names[0]])
    rclpy.shutdown()


if __name__ == '__main__':
    main()
