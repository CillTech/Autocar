#!/usr/bin/env python3
# Bộ điều phối 3 chế độ (Delivery / Follow-Me / Standby) và cổng an toàn /cmd_vel_cart
import math
import time


# ==============================================================================
# PHẦN LÕI: HÀM TOÁN HỌC, PHÂN VÙNG LIDAR & LỆNH BÁM MỤC TIÊU
# ==============================================================================

def clamp(value, lo, hi):
    # Ép giá trị nằm trong đoạn [lo, hi]
    return max(lo, min(hi, value))


def yaw_of(q):
    # Đổi quaternion (x, y, z, w) của ROS sang góc hướng yaw (rad) trên mặt phẳng 2D
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def scan_flags(ranges, angle_min, angle_increment, range_min, range_max, offset_x):
    # Quét toàn bộ tia LiDAR trong hệ tọa độ base_footprint, trả về (front, near):
    # - front: có vật cản trong hộp chữ nhật ngay trước mũi xe (dài 0.78 m, rộng ±0.36 m)
    # - near : có vật cản trong vòng tròn bảo vệ thân xe bán kính 0.42 m
    front = near = False
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_increment
        # Đổi từ tọa độ cực (r, a) sang (x, y) và cộng offset_x vị trí gắn LiDAR so với tâm xe
        x, y = offset_x + r * math.cos(a), r * math.sin(a)
        if 0.0 < x < 0.78 and abs(y) < 0.36:
            front = True
        if math.hypot(x, y) < 0.42:
            near = True
    return front, near


def follow_command(robot, target, desired_gap=1.10, max_speed=0.45):
    # Luật bám cơ bản: giữ khoảng cách desired_gap, dừng nếu quá gần (<0.90 m) hoặc quá xa (>5 m)
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    d = math.hypot(dx, dy)
    if d < 0.90:
        return 0.0, 0.0, d, 'target_too_close'
    if d > 5.0:
        return 0.0, 0.0, d, 'target_too_far'
    # Góc lệch giữa hướng mũi xe hiện tại và hướng nhìn thẳng tới người
    angle = math.atan2(math.sin(math.atan2(dy, dx) - robot[2]),
                       math.cos(math.atan2(dy, dx) - robot[2]))
    w = clamp(1.5 * angle, -0.60, 0.60)
    if abs(angle) < 0.06:
        w = 0.0  # vùng chết nhỏ để xe đỡ lắc nhẹ khi đã thẳng hướng
    if d <= desired_gap - 0.05:
        return 0.0, 0.0, d, 'target_too_close'
    if abs(angle) > 0.50:
        return 0.0, w, d, 'align_or_hold'  # lệch góc lớn thì xoay tại chỗ trước

    # Chiếu vận tốc người lên hướng nối xe-người (radial) để bù vận tốc tiến
    radial = (target[2] * dx + target[3] * dy) / max(d, 1e-6)
    v = clamp(0.9 * (d - desired_gap) + radial, 0.0, max_speed) * max(0.0, math.cos(angle))
    # Giới hạn vận tốc theo công thức phanh v <= sqrt(2*a*s) với a = 0.30 m/s^2
    remaining = max(0.0, d - desired_gap + 0.05)
    v = min(v, math.sqrt(2.0 * 0.30 * remaining))
    return v, w, d, 'following'


# ==============================================================================
# NODE ROS 2: ĐIỀU PHỐI MODE, HỦY GOAL NAV2 AN TOÀN & CHỌN MỤC TIÊU
# ==============================================================================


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

    # Danh sách toàn bộ Action của Nav2 cần theo dõi/hủy khi đổi mode để tránh xe chạy đè lệnh
    ACTIONS = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
               'follow_path', 'spin', 'backup', 'drive_on_heading', 'assisted_teleop', 'wait')
    TOP = ACTIONS[:3]  # 3 action điều hướng cấp cao (chỉ cho Nav2 lái xe khi 1 trong 3 action này active)
    ACTIVE = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}
    # QoS transient_local để node mở sau (như mode_panel) nhận được ngay trạng thái cuối cùng
    status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)

    class Manager(Node):
        def __init__(self):
            super().__init__('autocar_mode_manager')
            self.declare_parameter('target', 'walker_1')
            self.declare_parameter('follow_mode', 'target')
            self.declare_parameter('desired_gap', 1.10)
            self.declare_parameter('auto_standby', True)
            self.declare_parameter('auto_resume', True)
            self.ALL_WALKERS = tuple(f'walker_{i}' for i in range(1, 5))
            self.target_name = self.get_parameter('target').value
            self.follow_mode = str(self.get_parameter('follow_mode').value).strip().lower()
            if self.follow_mode not in ('target', 'nearest'):
                self.follow_mode = 'target'
            self.gap_set = float(self.get_parameter('desired_gap').value)
            if not 0.95 <= self.gap_set <= 2.0 or self.target_name not in self.ALL_WALKERS:
                raise ValueError('Invalid target or desired_gap')
            self.auto_standby = self.get_parameter('auto_standby').value
            self.mode = 'delivery'
            self.pending = None
            self.reason = 'startup_delivery'
            self.robot = self.target = None
            self.targets = {}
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
            self.create_subscription(String, '/autocar/follow_mode', self.on_follow_mode, 10)
            self.create_subscription(String, '/autocar/follow_target', self.on_follow_target, 10)
            self.create_subscription(Twist, '/cmd_vel', self.on_nav, 10)
            self.create_subscription(Odometry, '/odom', lambda m: self.on_odom(m, None), qos_profile_sensor_data)
            for w in self.ALL_WALKERS:
                self.create_subscription(
                    Odometry, f'/{w}/odom',
                    lambda m, name=w: self.on_odom(m, name),
                    qos_profile_sensor_data,
                )
            self.create_subscription(LaserScan, '/scan', lambda m: self.on_scan(m, '2d'), qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_3d', lambda m: self.on_scan(m, '3d'), qos_profile_sensor_data)
            for a in ACTIONS:
                self.create_subscription(GoalStatusArray, f'/{a}/_action/status',
                                         lambda m, name=a: self.on_status(name, m), status_qos)
            # Wall/steady-time watchdog still runs when Gazebo is paused or slow.
            self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.1, self.tick, clock=self.timer_clock)
            self.get_logger().info(f'DELIVERY; target={self.target_name}; output=/cmd_vel_cart. Do not use with unpatched launch.')
            self.report(force=True)

        def now_sim(self):
            return self.get_clock().now().nanoseconds/1e9

        def report(self, force=False):
            now = time.monotonic()
            if force or now-self.last_report >= 1.0:
                s = String()
                tag = f' [{self.follow_mode}:{self.target_name}]' if self.mode == 'follow_me' else ''
                s.data = f'{self.mode}{tag} | {self.reason}' + (f' | pending={self.pending}' if self.pending else '')
                self.state_pub.publish(s)
                self.last_report = now

        def set_active_target(self, name):
            # Chuyển mục tiêu đang bám và reset trạng thái tuyến cũ để tránh xe chạy theo đường cũ
            if name not in self.ALL_WALKERS or name == self.target_name:
                return
            self.target_name = name
            self.target = self.targets.get(name)
            self.still_since = None
            self.follow_controller.set_target(name)
            self.get_logger().info(f'Switched follow target to {name}')

        def on_follow_mode(self, m):
            # Nhận lệnh đổi chế độ con của Follow-Me: 'nearest' (gần nhất) hoặc 'target' (chỉ định)
            wanted = m.data.strip().lower().replace('-', '_')
            if wanted not in ('nearest', 'target'):
                self.get_logger().warn(f'Unknown follow_mode: {wanted}')
                return
            if wanted != self.follow_mode:
                self.follow_mode = wanted
                self.follow_controller.clear_route()
                self.follow_controller.blocked_since = None
                self.follow_controller.attempts = 0
                self.still_since = None
                self.get_logger().info(f'Follow sub-mode set to: {wanted}')
                self.report(force=True)

        def on_follow_target(self, m):
            # Đổi người được chỉ định trực tiếp khi đang chạy (không cần restart node)
            wanted = m.data.strip().lower()
            if wanted not in self.ALL_WALKERS:
                self.get_logger().warn(f'Unknown follow_target: {wanted}')
                return
            self.follow_mode = 'target'
            self.set_active_target(wanted)
            self.follow_controller.clear_route()
            self.follow_controller.blocked_since = None
            self.follow_controller.attempts = 0
            self.report(force=True)

        def pick_nearest_target(self, now, sim):
            # Duyệt cả 4 walker có odom còn mới, chọn người có khoảng cách Euclid nhỏ nhất tới xe
            if not self.fresh(self.robot, now, sim):
                return
            rx, ry = self.robot[0][0], self.robot[0][1]
            best_name = None
            best_dist = math.inf
            for name in self.ALL_WALKERS:
                item = self.targets.get(name)
                if not self.fresh(item, now, sim):
                    continue
                d = math.hypot(item[0][0] - rx, item[0][1] - ry)
                if d < best_dist:
                    best_dist = d
                    best_name = name
            if best_name is not None:
                self.set_active_target(best_name)

        def stop(self):
            # Gửi vận tốc 0 ra /cmd_vel_cart để dừng xe ngay lập tức
            self.last_v = 0.0
            self.out.publish(Twist())

        def on_mode(self, m):
            # Khi đổi mode: khóa cổng lệnh về standby trước, hủy sạch goal Nav2 cũ rồi mới mở mode mới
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
            # Cập nhật cờ action nào của Nav2 đang chạy
            self.active[name] = any(g.status in ACTIVE for g in msg.status_list)
            if self.active[name] and self.mode != 'delivery':
                self.quiet_since = time.monotonic()

        def on_nav(self, msg):
            # Chỉ cho phép lệnh /cmd_vel từ Nav2 đi qua /cmd_vel_cart khi đang ở chế độ delivery
            if self.mode == 'delivery' and self.pending is None:
                self.nav = (msg, time.monotonic())
                if any(self.active[a] for a in TOP):
                    self.out.publish(msg)

        def on_odom(self, msg, walker_name):
            # Lưu vị trí xe (walker_name=None) hoặc vị trí + vận tốc thế giới của từng walker
            expected = walker_name+'_odom' if walker_name else 'odom'
            if msg.header.frame_id.lstrip('/') != expected:
                return
            p = msg.pose.pose.position
            yaw = yaw_of(msg.pose.pose.orientation)
            if walker_name:
                # Xoay vector vận tốc từ hệ thân walker sang hệ odom thế giới
                v = msg.twist.twist.linear
                pose = (p.x, p.y, math.cos(yaw)*v.x-math.sin(yaw)*v.y,
                        math.sin(yaw)*v.x+math.cos(yaw)*v.y)
            else:
                pose = (p.x, p.y, yaw)
            if not all(math.isfinite(v) for v in pose):
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            entry = (pose, time.monotonic(), stamp)
            if walker_name:
                self.targets[walker_name] = entry
                if walker_name == self.target_name:
                    self.target = entry
            else:
                self.robot = entry

        def on_scan(self, msg, key):
            # Kiểm tra frame của /scan (lidar_link, lệch trước +0.20 m) và /scan_3d (base_footprint)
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
            # Dữ liệu chỉ được coi là còn mới nếu nhận trong 2.5s thực và lệch đồng hồ sim <= 0.8s
            return item is not None and now-item[1] < 2.5 and -0.2 <= sim-item[2] <= 0.8

        def cancel_tick(self, now):
            # Gửi lệnh hủy toàn bộ goal Nav2 đang chạy khi chuyển mode;
            # tự bỏ qua các request treo quá 2.0s để behavior_server timeout không làm kẹt mode
            if not hasattr(self, 'future_times'):
                self.future_times = {}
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
                    self.future_times.pop(a, None)
                elif now - self.future_times.get(a, now) > 2.0:
                    if not self.active[a]:
                        self.cancel_seen.add(a)
                    del self.futures[a]
                    self.future_times.pop(a, None)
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
                    self.future_times[a] = now

        def release_ready(self, now):
            # Điều kiện mở khóa chuyển sang mode mới sau khi mọi goal Nav2 cũ đã tắt hẳn
            ready = {a for a,c in self.cancel_clients.items() if c.service_is_ready()}
            return (self.out.get_subscription_count() > 0 and 'navigate_to_pose' in ready
                    and not any(self.active.values()) and not self.futures
                    and (ready <= self.cancel_seen or now - self.quiet_since >= 2.0)
                    and now - self.quiet_since >= 1.0)

        def tick(self):
            now = time.monotonic()
            sim = self.now_sim()
            dt = 0.0 if self.last_sim is None else clamp(sim-self.last_sim, 0.0, 0.2)
            if self.last_sim is not None and sim < self.last_sim:
                self.follow_controller.resume.clear()
                self.on_mode(String(data='standby'))
                self.robot = self.target = None
                self.targets.clear()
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
            if self.follow_mode == 'nearest':
                self.pick_nearest_target(now, sim)
            self.target = self.targets.get(self.target_name)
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
