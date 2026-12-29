#!/usr/bin/env python3
"""Autocar simulation-only command arbiter and ground-truth Follow-Me."""
import math
import time


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def yaw_of(q):
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def follow_command(robot, target, desired_gap=1.10, max_speed=0.45):
    """robot=(x,y,yaw), target=(x,y,world_vx,world_vy). Return v,w,gap,reason."""
    dx, dy = target[0]-robot[0], target[1]-robot[1]
    d = math.hypot(dx, dy)
    if d < 0.90:
        return 0.0, 0.0, d, 'target_too_close'
    if d > 5.0:
        return 0.0, 0.0, d, 'target_too_far'
    angle = math.atan2(math.sin(math.atan2(dy, dx)-robot[2]),
                       math.cos(math.atan2(dy, dx)-robot[2]))
    w = clamp(1.5*angle, -0.60, 0.60)
    if abs(angle) < 0.06:
        w = 0.0
    if d <= desired_gap-0.05:
        return 0.0, 0.0, d, 'target_too_close'

    if abs(angle) > 0.50:
        return 0.0, w, d, 'align_or_hold'
    radial = (target[2]*dx+target[3]*dy)/max(d, 1e-6)
    v = clamp(0.9*(d-desired_gap)+radial, 0.0, max_speed)*max(0.0, math.cos(angle))
    # Reduce approach speed near the desired following distance.
    remaining = max(0.0, d-desired_gap+0.05)
    brake_limit = math.sqrt(2.0*0.30*remaining)
    v = min(v, brake_limit)
    return v, w, d, 'following'


def scan_flags(ranges, angle_min, angle_increment, range_min, range_max, offset_x):
    """Conservative stop zones in base_footprint coordinates, metres."""
    front = near = False
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i*angle_increment
        x, y = offset_x+r*math.cos(a), r*math.sin(a)
        if 0.0 < x < 0.78 and abs(y) < 0.36:
            front = True
        if math.hypot(x, y) < 0.52:
            near = True
    return front, near


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String, Float32
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from action_msgs.srv import CancelGoal
    from follow_v2 import FollowController

    ACTIONS = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
               'follow_path', 'spin', 'backup', 'drive_on_heading', 'assisted_teleop', 'wait')
    TOP = ACTIONS[:3]
    ACTIVE = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}
    status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)

    class Manager(Node):
        def __init__(self):
            super().__init__('autocar_mode_manager')
            self.declare_parameter('target', 'walker_1')
            self.declare_parameter('desired_gap', 1.10)
            self.declare_parameter('auto_standby', True)
            self.declare_parameter('auto_resume', True)
            self.target_name = self.get_parameter('target').value
            self.gap_set = float(self.get_parameter('desired_gap').value)
            if not 0.95 <= self.gap_set <= 2.0 or self.target_name not in [f'walker_{i}' for i in range(1,5)]:
                raise ValueError('Invalid target or desired_gap')
            self.auto_standby = self.get_parameter('auto_standby').value
            self.mode = 'standby'
            self.pending = None
            self.reason = 'startup'
            self.robot = self.target = None
            self.scans = {}
            self.nav = None
            self.active = {a: False for a in ACTIONS}
            self.cancel_clients = {a: self.create_client(CancelGoal, f'/{a}/_action/cancel_goal') for a in ACTIONS}
            self.cancel_seen = set()
            self.futures = {}
            self.last_cancel = 0.0
            self.quiet_since = time.monotonic()
            self.last_sim = None
            self.last_v = 0.0
            self.still_since = None
            self.last_report = 0.0
            self.out = self.create_publisher(Twist, '/cmd_vel_cart', 10)
            self.state_pub = self.create_publisher(String, '/autocar/mode_status', status_qos)
            self.distance_pub = self.create_publisher(Float32, '/autocar/follow_distance', 10)
            self.follow_controller = FollowController(self)
            self.create_subscription(String, '/autocar/mode', self.on_mode, 10)
            self.create_subscription(Twist, '/cmd_vel', self.on_nav, 10)
            self.create_subscription(Odometry, '/odom', lambda m: self.on_odom(m, False), qos_profile_sensor_data)
            self.create_subscription(Odometry, f'/{self.target_name}/odom', lambda m: self.on_odom(m, True), qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', lambda m: self.on_scan(m, '2d'), qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_3d', lambda m: self.on_scan(m, '3d'), qos_profile_sensor_data)
            for a in ACTIONS:
                self.create_subscription(GoalStatusArray, f'/{a}/_action/status',
                                         lambda m, name=a: self.on_status(name, m), status_qos)
            # Wall/steady-time watchdog still runs when Gazebo is paused or slow.
            self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.1, self.tick, clock=self.timer_clock)
            self.get_logger().info(f'STANDBY; target={self.target_name}; output=/cmd_vel_cart. Do not use with unpatched launch.')
            self.report(force=True)

        def now_sim(self):
            return self.get_clock().now().nanoseconds/1e9

        def report(self, force=False):
            now = time.monotonic()
            if force or now-self.last_report >= 1.0:
                s = String()
                s.data = f'{self.mode} | {self.reason}' + (f' | pending={self.pending}' if self.pending else '')
                self.state_pub.publish(s)
                self.last_report = now

        def stop(self):
            self.last_v = 0.0
            self.out.publish(Twist())

        def on_mode(self, m):
            wanted = m.data.strip().lower().replace('-', '_')
            if wanted not in ('standby', 'follow_me', 'delivery'):
                self.get_logger().warn(f'Unknown mode: {wanted}')
                return
            if wanted == self.mode and self.pending is None:
                if wanted == 'standby':
                    self.follow_controller.reset()
                    self.still_since = None
                    self.stop()
                    self.reason = 'manual_stop'
                    self.report(force=True)
                return
            if wanted == self.pending:
                return
            self.follow_controller.reset()
            self.stop()
            self.nav = None
            self.mode = 'standby'
            self.pending = None if wanted == 'standby' else wanted
            self.reason = 'manual_stop' if wanted == 'standby' else 'canceling_old_goals'
            self.cancel_seen.clear()
            self.quiet_since = time.monotonic()
            self.last_cancel = 0.0
            self.still_since = None
            self.get_logger().info(f'Requested {wanted}; command gate closed immediately')
            self.report(force=True)

        def on_status(self, name, msg):
            self.active[name] = any(g.status in ACTIVE for g in msg.status_list)
            if self.active[name] and self.mode != 'delivery':
                self.quiet_since = time.monotonic()

        def on_nav(self, msg):
            if self.mode == 'delivery' and self.pending is None:
                self.nav = (msg, time.monotonic())
                if any(self.active[a] for a in TOP):
                    self.out.publish(msg)

        def on_odom(self, msg, target):
            expected = self.target_name+'_odom' if target else 'odom'
            if msg.header.frame_id.lstrip('/') != expected:
                return
            p = msg.pose.pose.position
            yaw = yaw_of(msg.pose.pose.orientation)
            if target:
                v = msg.twist.twist.linear
                pose = (p.x, p.y, math.cos(yaw)*v.x-math.sin(yaw)*v.y,
                        math.sin(yaw)*v.x+math.cos(yaw)*v.y)
            else:
                pose = (p.x, p.y, yaw)
            if not all(math.isfinite(v) for v in pose):
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            entry = (pose, time.monotonic(), stamp)
            if target:
                self.target = entry
            else:
                self.robot = entry

        def on_scan(self, msg, key):
            # Only accept the known frames from this project's launch/Xacro.
            expected = 'lidar_link' if key == '2d' else 'base_footprint'
            if msg.header.frame_id.lstrip('/') != expected or not msg.ranges:
                return
            if not any((math.isfinite(r) and msg.range_min <= r <= msg.range_max) or r == math.inf
                       for r in msg.ranges):
                return
            flags = scan_flags(msg.ranges, msg.angle_min, msg.angle_increment,
                               msg.range_min, msg.range_max, 0.20 if key == '2d' else 0.0)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            self.scans[key] = (flags, time.monotonic(), stamp)

        def fresh(self, item, now, sim):
            return item is not None and now-item[1] < 2.5 and -0.2 <= sim-item[2] <= 0.8

        def cancel_tick(self, now):
            # A zero GoalInfo cancels all goals on the corresponding action server.
            # Inspect status too; a cancel reply is not the same as a finished goal.
            for a, f in list(self.futures.items()):
                if f.done():
                    try:
                        response = f.result()
                        if response.return_code in (0, 1):
                            self.cancel_seen.add(a)
                        else:
                            self.get_logger().warn(f'{a}: cancel response {response.return_code}')
                    except Exception as e:
                        self.get_logger().warn(f'{a}: cancel failed: {e}')
                    del self.futures[a]
            if self.mode == 'delivery' and self.pending is None:
                return
            if any(self.active.values()):
                self.quiet_since = now
            if now-self.last_cancel < 1.0:
                return
            self.last_cancel = now
            for a, c in self.cancel_clients.items():
                if c.service_is_ready() and a not in self.futures and (a not in self.cancel_seen or self.active[a]):
                    self.futures[a] = c.call_async(CancelGoal.Request())

        def release_ready(self, now):
            ready = {a for a,c in self.cancel_clients.items() if c.service_is_ready()}
            return (self.out.get_subscription_count() > 0 and 'navigate_to_pose' in ready
                    and ready <= self.cancel_seen and not self.futures
                    and not any(self.active.values()) and now-self.quiet_since >= 1.5)

        def tick(self):
            now = time.monotonic()
            sim = self.now_sim()
            dt = 0.0 if self.last_sim is None else clamp(sim-self.last_sim, 0.0, 0.2)
            if self.last_sim is not None and sim < self.last_sim:
                self.follow_controller.resume.clear()
                self.on_mode(String(data='standby'))
                self.robot = self.target = None
                self.scans.clear()
            self.last_sim = sim
            self.cancel_tick(now)
            if self.pending and self.release_ready(now):
                self.mode, self.pending = self.pending, None
                self.nav = None
                self.reason = 'ready'
                self.get_logger().info(f'Mode active: {self.mode}')
                self.report(force=True)
            if self.mode == 'standby':
                if self.out.get_subscription_count() == 0:
                    self.reason = 'no_cart_subscriber_check_runros1_argument'
                elif self.pending:
                    self.reason = 'canceling_old_goals'
                elif self.reason == 'no_cart_subscriber_check_runros1_argument':
                    self.reason = 'standby_ready'
                self.stop()
                if self.pending is None and self.out.get_subscription_count() > 0:
                    self.follow_controller.standby_tick(now, sim, dt)
            elif self.mode == 'delivery':
                if self.nav is None or now-self.nav[1] > 2.5 or not any(self.active[a] for a in TOP):
                    self.stop()
                    self.reason = 'waiting_for_new_nav2_goal_or_cmd'
                else:
                    self.reason = 'nav2_controls_cart'
            elif self.mode == 'follow_me':
                self.follow_tick(now, sim, dt)
            self.report()

        def follow_tick(self, now, sim, dt):
            self.follow_controller.tick(now, sim, dt)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Manager()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            # Give DDS several chances to deliver the stop before graceful exit.
            for _ in range(5):
                node.stop(); time.sleep(0.05)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
