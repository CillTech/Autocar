#!/usr/bin/env python3
# Bảng nút bấm nổi (Always-on-Top) chuyển chế độ Delivery / Follow-Me / Standby
import sys
import threading

try:
    import tkinter as tk
except ImportError:
    print('Thiếu tkinter. Cài bằng: sudo apt install -y python3-tk', file=sys.stderr)
    sys.exit(1)

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String


# ==============================================================================
# PHẦN LÕI: GIAO TIẾP TOPIC VỚI mode_manager.py
# ==============================================================================

class ModePanelNode(Node):
    # Node ROS 2 phát lệnh đổi mode/target và nhận trạng thái + khoảng cách theo thời gian thực

    def __init__(self, on_status, on_distance):
        super().__init__('autocar_mode_panel')
        self._on_status = on_status
        self._on_distance = on_distance

        # Khớp QoS transient_local với mode_manager để nhận ngay trạng thái lúc mới mở GUI
        status_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._mode_pub = self.create_publisher(String, '/autocar/mode', 10)
        self._follow_mode_pub = self.create_publisher(String, '/autocar/follow_mode', 10)
        self._follow_target_pub = self.create_publisher(String, '/autocar/follow_target', 10)
        self.create_subscription(String, '/autocar/mode_status', self._handle_status, status_qos)
        self.create_subscription(Float32, '/autocar/follow_distance', self._handle_distance, 10)

    def send_mode(self, mode: str):
        self._mode_pub.publish(String(data=mode))
        self.get_logger().info(f'Sent mode: {mode}')

    def send_follow_mode(self, follow_mode: str):
        self._follow_mode_pub.publish(String(data=follow_mode))
        self.get_logger().info(f'Sent follow_mode: {follow_mode}')

    def send_follow_target(self, target: str):
        self._follow_target_pub.publish(String(data=target))
        self.get_logger().info(f'Sent follow_target: {target}')

    def _handle_status(self, msg: String):
        self._on_status(msg.data)

    def _handle_distance(self, msg: Float32):
        self._on_distance(msg.data)


# ==============================================================================
# GIAO DIỆN TKINTER
# ==============================================================================


class ModePanelApp:
    MODE_BUTTONS = [
        ('delivery', 'Delivery', '#1f6feb'),
        ('follow_me', 'Follow-Me', '#238636'),
        ('standby', 'Standby', '#da3633'),
    ]

    def __init__(self, root: tk.Tk, node: ModePanelNode):
        self.root = root
        self.node = node
        self.active_mode = ''

        root.title('Autocar Mode')
        root.resizable(False, False)
        root.configure(bg='#1e1e1e')
        root.attributes('-topmost', True)
        root.geometry('+30+80')

        self.status_var = tk.StringVar(value='Waiting for /autocar/mode_status...')
        self.dist_var = tk.StringVar(value='Distance: -- m')
        self.topmost_var = tk.BooleanVar(value=True)
        self.follow_mode_var = tk.StringVar(value='target')
        self.target_var = tk.StringVar(value='walker_3')

        header = tk.Frame(root, bg='#1e1e1e')
        header.pack(fill='x', padx=10, pady=(8, 4))
        tk.Label(
            header,
            text='AUTOCAR MODE',
            font=('Sans', 10, 'bold'),
            fg='#e6edf3',
            bg='#1e1e1e',
        ).pack(side='left')

        btn_frame = tk.Frame(root, bg='#1e1e1e')
        btn_frame.pack(fill='x', padx=10, pady=4)

        self.buttons = {}
        for mode, label, color in self.MODE_BUTTONS:
            btn = tk.Button(
                btn_frame,
                text=label,
                width=10,
                font=('Sans', 10, 'bold'),
                fg='white',
                bg='#30363d',
                activebackground=color,
                activeforeground='white',
                relief='flat',
                bd=0,
                padx=8,
                pady=6,
                cursor='hand2',
                command=lambda m=mode: self._on_click(m),
            )
            btn.pack(side='left', padx=3)
            self.buttons[mode] = (btn, color)

        fm_frame = tk.Frame(root, bg='#1e1e1e')
        fm_frame.pack(fill='x', padx=10, pady=(4, 2))
        tk.Label(
            fm_frame,
            text='Follow:',
            font=('Sans', 9, 'bold'),
            fg='#8b949e',
            bg='#1e1e1e',
        ).pack(side='left', padx=(0, 4))
        for val, text in (('nearest', 'Gần nhất'), ('target', 'Chỉ định')):
            tk.Radiobutton(
                fm_frame,
                text=text,
                variable=self.follow_mode_var,
                value=val,
                command=lambda v=val: self.node.send_follow_mode(v),
                font=('Sans', 9),
                fg='#e6edf3',
                bg='#1e1e1e',
                selectcolor='#30363d',
                activebackground='#1e1e1e',
                activeforeground='#e6edf3',
            ).pack(side='left', padx=2)

        opt = tk.OptionMenu(
            fm_frame,
            self.target_var,
            'walker_1', 'walker_2', 'walker_3', 'walker_4',
            command=self._on_target_change,
        )
        opt.configure(
            font=('Sans', 9),
            fg='#e6edf3',
            bg='#30363d',
            activebackground='#1f6feb',
            activeforeground='white',
            highlightthickness=0,
            bd=0,
            width=8,
        )
        opt['menu'].configure(bg='#30363d', fg='#e6edf3', font=('Sans', 9))
        opt.pack(side='right', padx=(4, 0))

        info_frame = tk.Frame(root, bg='#161b22', padx=8, pady=6)
        info_frame.pack(fill='x', padx=10, pady=(6, 4))

        tk.Label(
            info_frame,
            textvariable=self.status_var,
            font=('Monospace', 9),
            fg='#c9d1d9',
            bg='#161b22',
            anchor='w',
            wraplength=310,
            justify='left',
        ).pack(fill='x')

        footer = tk.Frame(root, bg='#1e1e1e')
        footer.pack(fill='x', padx=10, pady=(2, 8))

        tk.Label(
            footer,
            textvariable=self.dist_var,
            font=('Monospace', 9),
            fg='#8b949e',
            bg='#1e1e1e',
        ).pack(side='left')

        tk.Checkbutton(
            footer,
            text='Always on top',
            variable=self.topmost_var,
            command=self._toggle_topmost,
            font=('Sans', 8),
            fg='#8b949e',
            bg='#1e1e1e',
            selectcolor='#30363d',
            activebackground='#1e1e1e',
            activeforeground='#e6edf3',
        ).pack(side='right')

    def _on_click(self, mode: str):
        # Gửi lệnh chuyển chế độ chính (Delivery / Follow-Me / Standby) và tô sáng tạm ngay
        self.node.send_mode(mode)
        self._highlight(mode)

    def _on_target_change(self, target: str):
        # Đổi walker từ dropdown thì tự chuyển radio sang 'Chỉ định' và gửi topic ngay
        self.follow_mode_var.set('target')
        self.node.send_follow_target(target)

    def _highlight(self, mode: str):
        self.active_mode = mode
        for key, (btn, color) in self.buttons.items():
            btn.configure(bg=color if key == mode else '#30363d')

    def _toggle_topmost(self):
        self.root.attributes('-topmost', self.topmost_var.get())

    def update_status(self, text: str):
        # Cập nhật text trên luồng GUI (root.after) vì callback ROS chạy ở thread khác;
        # ưu tiên tô sáng mode đang pending= để không nháy đỏ nút Standby lúc đang chuyển mode
        def _apply():
            self.status_var.set(f'Status: {text}')
            lower = text.strip().lower()
            for mode in ('delivery', 'follow_me', 'standby'):
                if f'pending={mode}' in lower:
                    self._highlight(mode)
                    return
            for mode in ('delivery', 'follow_me', 'standby'):
                if lower.startswith(mode):
                    self._highlight(mode)
                    break

        self.root.after(0, _apply)

    def update_distance(self, value: float):
        # Hiển thị khoảng cách tâm-tâm giữa xe và người mục tiêu hiện tại
        self.root.after(0, lambda: self.dist_var.set(f'Distance: {value:.2f} m'))


def main():
    rclpy.init()
    root = tk.Tk()

    app_holder = {}
    node = ModePanelNode(
        on_status=lambda s: app_holder['app'].update_status(s) if 'app' in app_holder else None,
        on_distance=lambda d: app_holder['app'].update_distance(d) if 'app' in app_holder else None,
    )
    app = ModePanelApp(root, node)
    app_holder['app'] = app

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

