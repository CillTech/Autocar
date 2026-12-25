#!/usr/bin/env python3
"""Send the medical supply cart to hospital rooms and log navigation results.

Run (after Nav2 is active with hospital_map.yaml and hospital_cart_nav2.yaml):
    python3 ~/ros2_ws/hospital_demo/run_hospital_goals.py --laps 1 --tag hospital_test
"""
import argparse
import csv
import math
import sys

# Replace these sample coordinates (x, y) with points measured in RViz on your hospital_map.
GOALS = [
    ('supply_depot', 0.0, 12.0),
    ('ward_A', 4.0, 12.0),
    ('ward_B', 4.0, 5.0),
    ('corridor_center', 0.0, 5.0),
]


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--laps', type=int, default=1)
    ap.add_argument('--tag', default='hospital_run')
    ap.add_argument('--timeout', type=float, default=180.0,
                    help='give up on a goal after this many simulation seconds')
    ap.add_argument('--init-x', type=float, default=0.0)
    ap.add_argument('--init-y', type=float, default=12.0)
    ap.add_argument('--init-yaw', type=float, default=0.0)
    args, _ = ap.parse_known_args()

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

    rclpy.init(args=[sys.argv[0], '--ros-args', '-p', 'use_sim_time:=true'])
    nav = BasicNavigator()

    def make_pose(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = nav.get_clock().now().to_msg()
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    odom = {'last': None, 'dist': 0.0}

    def on_odom(msg):
        q = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if odom['last'] is not None:
            odom['dist'] += math.hypot(q[0] - odom['last'][0], q[1] - odom['last'][1])
        odom['last'] = q

    nav.create_subscription(Odometry, '/odom', on_odom, 10)

    nav.setInitialPose(make_pose(args.init_x, args.init_y, args.init_yaw))
    nav.waitUntilNav2Active()

    sim_now = lambda: nav.get_clock().now().nanoseconds * 1e-9
    rows = []
    for lap in range(1, args.laps + 1):
        for name, gx, gy in GOALS:
            odom['dist'] = 0.0
            t0 = sim_now()
            if not nav.goToPose(make_pose(gx, gy, 0.0)):
                rows.append([lap, name, 'REJECTED', 0.0, 0.0, 0])
                print(f'lap {lap} {name}: goal rejected')
                continue
            recoveries = 0
            while not nav.isTaskComplete():
                fb = nav.getFeedback()
                if fb is not None:
                    recoveries = fb.number_of_recoveries
                if sim_now() - t0 > args.timeout:
                    nav.cancelTask()
            result = nav.getResult()
            label = {
                TaskResult.SUCCEEDED: 'SUCCEEDED',
                TaskResult.CANCELED: 'CANCELED/TIMEOUT',
                TaskResult.FAILED: 'FAILED',
            }.get(result, str(result))
            elapsed = sim_now() - t0
            rows.append([lap, name, label, round(elapsed, 1), round(odom['dist'], 2), recoveries])
            print(f'lap {lap} {name:16s} {label:17s} {elapsed:6.1f} s  '
                  f'{odom["dist"]:5.2f} m  recoveries={recoveries}')

    out = f'results_{args.tag}.csv'
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['lap', 'goal', 'result', 'time_s', 'distance_m', 'recoveries'])
        w.writerows(rows)

    ok = [r for r in rows if r[2] == 'SUCCEEDED']
    print(f'\n{len(ok)}/{len(rows)} goals succeeded')
    if ok:
        print(f'mean time {sum(r[3] for r in ok)/len(ok):.1f} s, '
              f'mean distance {sum(r[4] for r in ok)/len(ok):.2f} m, '
              f'total recoveries {sum(r[5] for r in rows)}')
    print(f'saved {out}')
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

