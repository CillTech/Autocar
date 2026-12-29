#!/usr/bin/env python3
# Điều khiển người đi tuần trong Gazebo và chỉ nhường đường khi xe ở phía trước mặt
import argparse
import math
import sys


# ==============================================================================
# PHẦN LÕI: LOGIC NHƯỜNG ĐƯỜNG & TUẦN TRA (không phụ thuộc ROS 2)
# ==============================================================================

def should_yield(person, cart, axis, along, yielding=False):
    # Chỉ nhường khi xe nằm trong dải phía trước mặt người (bỏ qua 2 bên & sau lưng)
    dx = cart[0] - person[0]
    dy = cart[1] - person[1]
    direction = 1.0 if along > 0 else -1.0

    # Chiếu vị trí xe lên trục di chuyển của người: > 0 là phía trước, < 0 là sau lưng
    ahead = (dx if axis == 'x' else dy) * direction
    lateral = abs(dy if axis == 'x' else dx)
    distance = math.hypot(dx, dy)

    # Dùng ngưỡng trễ (hysteresis) 1.35 m / 1.50 m để người khỏi giật dừng-đi liên tục
    limit = 1.50 if yielding else 1.35
    return ahead > 0.25 and lateral <= 0.65 and distance <= limit


class Patrol:
    # Bộ đếm hành trình đi-về trên 1 trục cố định (x hoặc y)

    def __init__(self, length, speed, pause):
        self.length = abs(length)
        self.speed = abs(speed)
        self.pause = pause
        self.direction = 1          # +1: đi tới, -1: quay về điểm xuất phát
        self.pause_left = 0.0

    def step(self, dt, progress):
        # Trả về vận tốc có dấu dọc theo làn dựa trên quãng đường đã đi (progress)
        if self.pause_left > 0.0:
            self.pause_left -= dt
            return 0.0
        if self.direction > 0 and progress >= self.length:
            self.direction = -1
            self.pause_left = self.pause
            return 0.0
        if self.direction < 0 and progress <= 0.0:
            self.direction = 1
            self.pause_left = self.pause
            return 0.0
        return self.direction * self.speed


# ==============================================================================
# NODE ROS 2: ĐỌC ODOM & PHÁT /cmd_vel + /patrol_state
# ==============================================================================


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', required=True, help='model name, e.g. walker_1')
    ap.add_argument('--axis', choices=['x', 'y'], required=True)
    ap.add_argument('--distance', type=float, required=True)
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--pause', type=float, default=1.0)
    ap.add_argument('--follow-demo',
                    choices=['true', 'false'],
                    default='false')
    args, _ = ap.parse_known_args()

    demo = args.follow_demo == 'true'

    # Chế độ demo Follow-Me: giới hạn tốc độ 0.25 m/s và dừng đầu hành lang 4.5s để dễ test Auto-Standby
    if demo:
        args.speed = min(abs(args.speed), 0.25)
        args.pause = max(args.pause, 4.5)

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data

    # Gazebo publishes /clock, so every node must follow simulation time.
    rclpy.init(args=[sys.argv[0], '--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('patrol_' + args.name)
    pub = node.create_publisher(Twist, f'/{args.name}/cmd_vel', 10)
    status_pub = node.create_publisher(String, f'/{args.name}/patrol_state', 10)

    patrol = Patrol(args.distance, args.speed, args.pause)
    sign = 1.0 if args.distance >= 0 else -1.0
    state = {'odom0': None, 'odom_progress': None, 'dead_reckoned': 0.0,
             'last_t': None, 'last_cmd': 0.0, 'warned': False, 'moved_check_t': None,
             'start_progress': None}

    state.update({
        'person_xy': None,
        'cart_xy': None,
        'person_time': None,
        'cart_time': None,
        'yielding': False
    })

    def on_cart_odom(msg):
        p = msg.pose.pose.position
        state['cart_xy'] = (p.x, p.y)
        state['cart_time'] = (
            node.get_clock().now().nanoseconds * 1e-9
        )

    node.create_subscription(
        Odometry, '/odom',
        on_cart_odom, qos_profile_sensor_data
    )

    def on_odom(msg):
        p = msg.pose.pose.position
        state['person_xy'] = (p.x, p.y)
        state['person_time'] = (
            node.get_clock().now().nanoseconds * 1e-9
        )
        v = p.x if args.axis == 'x' else p.y
        if state['odom0'] is None:
            state['odom0'] = v
        state['odom_progress'] = sign * (v - state['odom0'])

    node.create_subscription(
        Odometry,
        f'/{args.name}/odom',
        on_odom,
        qos_profile_sensor_data if demo else 10
    )

    def tick():
        # Vòng lặp 20 Hz: cập nhật quãng đường, kiểm tra nhường đường và phát /cmd_vel
        now = node.get_clock().now().nanoseconds * 1e-9
        if state['last_t'] is None:
            state['last_t'] = now
            return
        dt = now - state['last_t']
        state['last_t'] = now
        if dt <= 0.0:                       # Gazebo chưa chạy /clock
            return
        dt = min(dt, 0.5)

        # Chế độ thường: vẫn chỉ nhường khi xe nằm phía trước mặt người (bỏ qua 2 bên & sau lưng)
        if not demo:
            person = state['person_xy']
            cart = state['cart_xy']

            if person is not None and cart is not None:
                blocked = should_yield(
                    person,
                    cart,
                    args.axis,
                    sign * patrol.direction,
                    state['yielding'],
                )
                state['yielding'] = blocked

                if state['yielding']:
                    state['last_cmd'] = 0.0
                    status_pub.publish(String(data='yielding'))
                    pub.publish(Twist())
                    return

        state['dead_reckoned'] += state['last_cmd'] * dt
        progress = (state['odom_progress'] if state['odom_progress'] is not None
                    else state['dead_reckoned'])

        cmd = patrol.step(dt, progress)
        requested_cmd = cmd
        if demo and cmd != 0.0:
            fresh = all(
                t is not None and 0 <= now-t <= 1.0
                for t in (
                    state['person_time'],
                    state['cart_time']
                )
            )

            if not fresh:
                cmd = 0.0
            else:
                blocked = should_yield(
                    state['person_xy'],
                    state['cart_xy'],
                    args.axis,
                    sign * cmd,
                    state['yielding']
                )

                if blocked != state['yielding']:
                    node.get_logger().info(
                        'Yielding to cart' if blocked
                        else 'Resuming patrol'
                    )

                state['yielding'] = blocked

                if blocked:
                    cmd = 0.0

        # Phân loại trạng thái phát lên /<walker>/patrol_state để mode_manager phân biệt dừng lịch trình hay nhường xe
        if requested_cmd == 0.0:
            patrol_state = 'task_pause'
        elif demo and not fresh:
            patrol_state = 'waiting_odom'
        elif demo and state['yielding']:
            patrol_state = 'yielding'
        else:
            patrol_state = 'moving'
        status_pub.publish(String(data=patrol_state))
        state['last_cmd'] = cmd

        msg = Twist()
        along = sign * cmd
        if args.axis == 'x':
            msg.linear.x = along
        else:
            msg.linear.y = along
        pub.publish(msg)

        # One-time sanity check: warn if we commanded motion but nothing moved.
        if state['odom_progress'] is not None and not state['warned']:
            if state['moved_check_t'] is None and cmd != 0.0:
                state['moved_check_t'] = now
                state['start_progress'] = progress
            elif state['moved_check_t'] is not None and now - state['moved_check_t'] > 5.0:
                if abs(progress - state['start_progress']) < 0.05:
                    node.get_logger().warn(
                        f'{args.name}: commanded to move but odometry shows no motion. '
                        'Check that the model is non-static and the plugin loaded.')
                state['warned'] = True

    node.create_timer(0.05, tick)
    node.get_logger().info(
        f'{args.name}: patrolling {abs(args.distance):.1f} m along {args.axis} '
        f'at {args.speed} m/s')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            pub.publish(Twist())            # stand still on exit
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
