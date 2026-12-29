#!/usr/bin/env python3
# Bộ điều khiển Follow-Me: PID khoảng cách, tự né nhường đường & tự tiếp cận tầm xa
import math
import time


# ==============================================================================
# PHẦN LÕI: PID, BÁM TRỰC TIẾP, CHỌN ĐIỂM NÉ & KIỂM TRA AN TOÀN TUYẾN
# ==============================================================================

def clamp(x, lo, hi):
    # Ép x nằm trong đoạn [lo, hi]
    return max(lo, min(hi, x))


def wrap(a):
    # Chuẩn hóa góc lệch về đoạn [-pi, pi]
    return math.atan2(math.sin(a), math.cos(a))


def gap_to(robot, target):
    # Khoảng cách Euclid giữa tâm xe và tâm người
    return math.hypot(target[0] - robot[0], target[1] - robot[1])


class GapPID:
    # PID khoảng cách kèm bù vận tốc xuyên tâm (feed-forward), lọc khâu D & chống bão hòa I

    def __init__(self, kp=.65, ki=.08, kd=.12):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev = None
        self.derivative = 0.0

    def step(self, error, radial, dt, limit):
        if dt <= 0:
            return 0.0
        raw_d = 0.0 if self.prev is None else (error - self.prev) / dt
        alpha = dt / (0.25 + dt)  # lọc thông thấp khâu D giảm giật khi odom nhiễu
        self.derivative += alpha * (clamp(raw_d, -1.5, 1.5) - self.derivative)
        self.prev = error

        candidate = clamp(self.integral + error * dt, -0.35, 0.35)
        base = self.kp * error + self.kd * self.derivative + radial
        trial = base + self.ki * candidate
        # Anti-windup: chỉ cộng dồn I khi chưa bão hòa hoặc sai số đang kéo về ngưỡng
        if 0 <= trial <= limit or (trial > limit and error < 0) or (trial < 0 and error > 0):
            self.integral = candidate
        return clamp(base + self.ki * self.integral, 0.0, limit)


def direct_command(robot, target, desired, dt, pid):
    # Điều khiển bám trực tiếp trong tầm 0.90 m – 5.0 m (dừng khi quá gần hoặc lệch góc lớn)
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    d = math.hypot(dx, dy)
    if d <= max(0.90, desired - 0.05):
        pid.reset()
        return 0., 0., 'target_too_close'
    if d > 5.0:
        pid.reset()
        return 0., 0., 'target_too_far'

    a = wrap(math.atan2(dy, dx) - robot[2])
    w = 0. if abs(a) < 0.06 else clamp(1.5 * a, -0.60, 0.60)
    if abs(a) > 0.45:
        pid.reset()
        return 0., w, 'align_or_hold'  # xoay hướng về người trước khi chạy tới

    radial = (target[2] * dx + target[3] * dy) / d
    cap = min(0.45, math.sqrt(2 * 0.30 * max(0., d - desired + 0.05)))
    v = pid.step(d - desired, radial, dt, cap) * max(0., math.cos(a))
    return v, w, 'following' if v > 0.005 else 'align_or_hold'


def candidate_goals(robot, target, desired, yielding, axis):
    # Sinh danh sách điểm đích tạm (trong hệ odom) để Risk-Aware A* kiểm tra và tìm đường
    dx, dy = robot[0] - target[0], robot[1] - target[1]
    d = max(math.hypot(dx, dy), 1e-6)
    if yielding:
        # Người đang nhường: ưu tiên lách sang phía gần hơn ra khỏi dải rộng 0.80 m của làn đi
        lateral = 1 if axis == 'x' else 0
        along = 1 - lateral
        side = 1. if robot[lateral] >= target[lateral] else -1.
        away = 1. if robot[along] >= target[along] else -1.
        goals = []
        for extra in (0., 0.20, 0.40):
            for direction in (side, -side):
                for forward in (0.30, 0.55):
                    q = list(robot[:2])
                    q[lateral] = target[lateral] + direction * max(
                        1.20 + extra,
                        direction * (robot[lateral] - target[lateral]) + 0.25 + extra,
                    )
                    q[along] += away * forward
                    goals.append(tuple(q))
        return sorted(goals, key=lambda q: math.hypot(q[0] - robot[0], q[1] - robot[1]))

    # Mặc định: nhắm vào điểm sau lưng người theo hướng vận tốc (thêm 2 điểm lệch ±0.30 m dự phòng)
    speed = math.hypot(target[2], target[3])
    ux, uy = (-target[2] / speed, -target[3] / speed) if speed > 0.04 else (dx / d, dy / d)
    return [(target[0] + desired * ux - s * uy, target[1] + desired * uy + s * ux) for s in (0., 0.30, -0.30)]


def segment_distance(p, a, b):
    # Khoảng cách ngắn nhất từ điểm p tới đoạn thẳng ab (kiểm tra va chạm xuyên đoạn)
    dx,dy=b[0]-a[0],b[1]-a[1]
    u=clamp(((p[0]-a[0])*dx+(p[1]-a[1])*dy)/max(dx*dx+dy*dy,1e-12),0.,1.)
    return math.hypot(a[0]+u*dx-p[0],a[1]+u*dy-p[1])


def path_safe(points, robot, target, min_gap):
    # Loại bỏ tuyến đi xuyên qua hoặc quá sát người mục tiêu (xét cả đoạn nối giữa 2 điểm)
    if not points or not all(math.isfinite(x) and math.isfinite(y) for x,y in points):
        return False
    p=(target[0],target[1]); start=(robot[0],robot[1])
    if math.hypot(points[0][0]-start[0],points[0][1]-start[1])>.65:
        return False
    chain=[start]+list(points)
    return all(segment_distance(p,a,b)>=min_gap for a,b in zip(chain,chain[1:]))


def retreat_segment_safe(robot, point, target, desired, yielding):
    # Kiểm tra 1 đoạn di chuyển khi xe đang đứng sát người nhường đường:
    # - Sàn cứng tuyệt đối: không bao giờ đi vào bán kính < 0.90 m quanh người
    # - Nếu đang trong vùng sát (<= desired - 0.03): chỉ cho đi hướng ra xa (tích vô hướng >= 0)
    d=gap_to(robot,target)
    if d<.90:
        return False
    normal=max(.90,desired-.06)
    if yielding and d<=desired-.05+.02:
        ax,ay=robot[0]-target[0],robot[1]-target[1]
        bx,by=point[0]-robot[0],point[1]-robot[1]
        return ax*bx+ay*by>=-1e-9 and segment_distance(target,robot,point)>=.90
    return segment_distance(target,robot,point)>=normal


def route_safe(points, robot, target, desired, yielding, check_start=False):
    # Kiểm tra toàn bộ chuỗi waypoint nối từ vị trí xe hiện tại đến hết tuyến
    if not points or not all(math.isfinite(x) and math.isfinite(y) for x,y in points):
        return False
    if check_start and gap_to(robot,points[0])>.65:
        return False
    chain=[robot[:2]]+list(points)
    return all(retreat_segment_safe(a,b,target,desired,yielding) for a,b in zip(chain,chain[1:]))


def forward_away(robot,target):
    # Trả True nếu mũi xe đang hướng ra xa (hoặc tiếp tuyến) so với người, tránh tiến vào người
    return ((robot[0]-target[0])*math.cos(robot[2])+
            (robot[1]-target[1])*math.sin(robot[2]))>=0.


class AutoResume:
    # Cơ chế tự bật lại Follow-Me (1 lần duy nhất) sau khi tự động Standby vì người dừng 3s;
    # hủy quyền ngay nếu người dùng bấm Standby thủ công hoặc mục tiêu đi quá 5 m
    def __init__(self): self.clear()
    def clear(self): self.armed=False; self.since=None; self.intent=None
    def arm(self): self.clear(); self.armed=True
    def ready(self, sim, dt, valid, moving, gap, desired, blocked, yielding=False):
        if not self.armed: return False
        if valid and gap>5.:
            self.clear(); return False
        # Người đang nhường (đứng yên) thì tự kích hoạt recovery để xe lách ra;
        # còn bình thường chỉ resume khi người thực sự bước đi lại
        intent='yield' if yielding else 'moving' if moving else None
        gap_ok=(gap>=.90 if yielding else gap>max(.90,desired-.05))
        if not valid or intent is None or not gap_ok or blocked:
            self.since=None; self.intent=None; return False
        if dt<=0.: return False
        # Debounce 0.5s mô phỏng để tránh nhảy mode do nhiễu odometry tức thời
        if self.since is None or self.intent!=intent:
            self.since=sim; self.intent=intent
        if sim-self.since<.5: return False
        self.clear(); return True


def yield_clearance(point, target, axis):
    # Khoảng cách vuông góc từ điểm né đến trục di chuyển của người
    return abs(point[1 if axis=='x' else 0]-target[1 if axis=='x' else 0])


def walker_has_passed(robot,target,axis):
    # Xác nhận người đã đi qua khỏi vị trí xe và đang đi xa dần ít nhất 0.90 m
    along=0 if axis=='x' else 1
    separation=target[along]-robot[along]
    return abs(separation)>=.90 and separation*target[along+2]>.04*abs(separation)


def route_command(robot, points, index, max_speed=.22, max_w=.45):
    # Bám theo chuỗi waypoint (không đi lùi):
    # - Tự nhảy sang waypoint kế tiếp khi cách điểm hiện tại < 0.24 m
    # - Lệch góc > 0.35 rad thì xoay tại chỗ trước rồi mới chạy thẳng
    if math.hypot(points[-1][0]-robot[0],points[-1][1]-robot[1])<=.12:
        return 0.,0.,len(points),'route_done'
    while index<len(points)-1 and math.hypot(points[index][0]-robot[0],points[index][1]-robot[1])<.24:
        index+=1
    dx,dy=points[index][0]-robot[0],points[index][1]-robot[1]
    a=wrap(math.atan2(dy,dx)-robot[2]); w=clamp(1.6*a,-max_w,max_w)
    v=0. if abs(a)>.35 else min(max_speed,.85*math.hypot(dx,dy))*max(0.,math.cos(a))
    return v,w,index,'detour_align' if v==0 else 'detour_following'


# ==============================================================================
# GIAO TIẾP NAV2 PLANNER (chỉ tính đường, không gửi lệnh lái NavigateToPose)
# ==============================================================================

class PlanOnly:
    # Client bất đồng bộ gọi /compute_path_to_pose (Risk-Aware A*) và chuyển đổi TF map <-> odom
    def __init__(self, node):
        from rclpy.action import ActionClient
        from nav2_msgs.action import ComputePathToPose
        from tf2_ros import Buffer, TransformListener
        self.node=node; self.Action=ComputePathToPose
        self.client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
        self.tf=Buffer(node=node); self.listener=TransformListener(self.tf,node)
        self.token=0; self.handle=None; self.pending=False; self.result=None; self.started=0.

    def reset(self):
        self.token+=1; self.pending=False; self.result=None
        if self.handle is not None:
            try: self.handle.cancel_goal_async()
            except Exception: pass
        self.handle=None

    def xy(self, x, y, dst, src):
        from rclpy.time import Time
        if dst==src: return x,y
        t=self.tf.lookup_transform(dst,src,Time()).transform
        q=t.rotation
        a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return t.translation.x+math.cos(a)*x-math.sin(a)*y, t.translation.y+math.sin(a)*x+math.cos(a)*y

    def request(self, point):
        if self.pending or not self.client.server_is_ready(): return False
        try: x,y=self.xy(*point,'map','odom')
        except Exception as exc:
            self.node.get_logger().warn(f'V2.2 TF: {exc}'); return False
        g=self.Action.Goal(); g.goal.header.frame_id='map'
        g.goal.header.stamp=self.node.get_clock().now().to_msg()
        g.goal.pose.position.x=x; g.goal.pose.position.y=y; g.goal.pose.orientation.w=1.
        g.planner_id='GridBased'; g.use_start=False
        self.token+=1; token=self.token; self.pending=True; self.result=None; self.started=time.monotonic(); self.requested=point
        try:
            f=self.client.send_goal_async(g)
            f.add_done_callback(lambda future:self.accepted(future,token))
        except Exception:
            self.pending=False; self.result=[]
        return True

    def accepted(self, future, token):
        try:
            h=future.result()
            if token!=self.token:
                if h.accepted: h.cancel_goal_async()
                return
            if not h.accepted: self.pending=False; self.result=[]; return
            self.handle=h
            h.get_result_async().add_done_callback(lambda f:self.finished(f,token))
        except Exception:
            if token==self.token: self.pending=False; self.result=[]

    def finished(self, future, token):
        if token!=self.token: return
        self.pending=False; self.handle=None; self.result=[]
        try:
            from action_msgs.msg import GoalStatus
            r=future.result()
            if r.status!=GoalStatus.STATUS_SUCCEEDED:
                self.node.get_logger().warn(f'V2.2 planner result status={r.status}'); return
            path=r.result.path; frame=path.header.frame_id or 'map'
            points=[self.xy(p.pose.position.x,p.pose.position.y,'odom',p.header.frame_id or frame) for p in path.poses]
            if points and math.hypot(points[-1][0]-self.requested[0],points[-1][1]-self.requested[1])<=.35:
                self.result=points
            else: self.node.get_logger().warn('V2.2 planner returned empty path or wrong endpoint')
        except Exception as exc:
            self.node.get_logger().warn(f'V2.2 planner result: {exc}'); self.result=[]


class FollowController:
    def __init__(self,node):
        from std_msgs.msg import String
        self.n=node; self.pid=GapPID(); self.planner=PlanOnly(node)
        self.patrols={}
        self.patrol=None
        for w in getattr(node,'ALL_WALKERS',(node.target_name,)):
            node.create_subscription(
                String,f'/{w}/patrol_state',
                lambda msg, name=w: self.on_patrol(name,msg),10
            )
        self.axis='x' if node.target_name in ('walker_1','walker_4') else 'y'
        self.resume=AutoResume()
        self.reset()

    def set_target(self,name):
        self.axis='x' if name in ('walker_1','walker_4') else 'y'
        self.patrol=self.patrols.get(name)
        self.clear_route()
        self.pid.reset()
        self.blocked_since=None; self.attempts=0; self.wait_pass_since=None

    def on_patrol(self,name,msg):
        entry=(msg.data,time.monotonic(),self.n.now_sim())
        self.patrols[name]=entry
        if name==self.n.target_name:
            self.patrol=entry

    def reset(self):
        self.resume.clear()
        self.pid.reset(); self.planner.reset(); self.path=[]; self.index=0
        self.blocked_since=None; self.attempts=0; self.candidates=[]; self.kind=None
        self.anchor=None; self.route_since=None; self.progress=None; self.last_progress_wall=None
        self.retry_after=0.
        self.wait_pass_since=None

    def patrol_state(self,now,sim):
        return self.patrol[0] if self.patrol and now-self.patrol[1]<2.5 and -.2<=sim-self.patrol[2]<=1. else 'unknown'

    def standby_tick(self,now,sim,dt):
        from std_msgs.msg import String
        n=self.n
        if not n.get_parameter('auto_resume').value:
            self.resume.clear(); return
        if not self.resume.armed: return
        valid=all(n.fresh(item,now,sim) for item in (n.robot,n.target,n.scans.get('2d'),n.scans.get('3d')))
        state=self.patrol_state(now,sim)
        valid=valid and state in ('moving','yielding','task_pause')
        gap=gap_to(n.robot[0],n.target[0]) if valid else 0.
        moving=valid and state=='moving' and math.hypot(*n.target[0][2:4])>.06
        yielding=valid and state=='yielding'
        # Front obstacles are expected during yielding. They still gate all
        # motion in tick()/command(); a near obstacle always prevents resume.
        blocked=not valid or any(n.active.values())
        if valid:
            blocked=blocked or any(n.scans[k][0][1] or (n.scans[k][0][0] and not yielding) for k in ('2d','3d'))
        if self.resume.ready(sim,dt,valid,moving,gap,n.gap_set,blocked,yielding=yielding):
            n.on_mode(String(data='follow_me'))
            n.reason='auto_resume_yield_recovery' if yielding else 'auto_resume_requested'
            n.report(force=True)
        elif not self.resume.armed:
            n.reason='auto_resume_out_of_range'; n.report(force=True)

    def clear_route(self):
        self.planner.reset(); self.path=[]; self.index=0; self.candidates=[]; self.kind=None
        self.anchor=None; self.route_since=None; self.progress=None

    def hold(self,reason):
        self.pid.reset(); self.n.reason=reason; self.n.stop()

    def command(self,v,w,reason,dt,front,near,accel=.30):
        from geometry_msgs.msg import Twist
        if near or (front and v>0.):
            self.hold('obstacle_stop'); return False
        if dt<=0.: return False
        v=min(v,self.n.last_v+accel*dt)
        cmd=Twist(); cmd.linear.x=v; cmd.angular.z=w
        self.n.last_v=v; self.n.reason=reason; self.n.out.publish(cmd)
        return True

    def plan_tick(self,robot,target,desired,sim,yielding,kind_override=None):
        # Xử lý vòng đời lập đường (detour né tường / né người / tiếp cận tầm xa > 5 m)
        kind=kind_override if kind_override else ('yield' if yielding else 'wall')
        if self.kind!=kind:
            self.clear_route(); self.kind=kind
        if self.planner.pending and time.monotonic()-self.planner.started>30.:
            self.planner.reset(); self.retry_after=sim+.5
        if self.planner.result is not None:
            pts=self.planner.result; self.planner.result=None
            # Grid planners may snap their first point to a cell center. Skip
            # only that tiny start offset, then validate the actual shortcut.
            if yielding and gap_to(robot,target)<=desired-.03 and len(pts)>1 and gap_to(robot,pts[0])<=.08:
                pts=pts[1:]
            if kind=='approach':
                valid=bool(pts) and all(math.isfinite(x) and math.isfinite(y) for x,y in pts) and gap_to(robot,pts[0])<=.85
            else:
                valid=route_safe(pts,robot,target,desired,yielding,check_start=True)
                if valid and kind=='yield' and yield_clearance(pts[-1],target,self.axis)<1.05:
                    valid=False
                    self.n.get_logger().info('V2.2: rejected endpoint inside yielding lane')
            if valid:
                self.n.get_logger().info(f'V2.2: accepted {kind} path with {len(pts)} points')
                self.path=pts; self.index=0; self.anchor=target[:2]; self.route_since=sim
                self.progress=(robot,sim)
                self.hold('approach_path_ready' if kind=='approach' else 'detour_path_ready'); return True
            self.n.get_logger().info('V2.2: rejected plan (empty, unsafe or insufficient clearance)')
        if self.planner.pending:
            self.hold('approach_planning' if kind=='approach' else 'detour_planning'); return True
        if sim<self.retry_after:
            self.hold('approach_wait' if kind=='approach' else 'detour_wait'); return True
        if not self.candidates:
            if self.attempts>0:
                if kind=='approach':
                    self.attempts=0; self.retry_after=sim+1.5
                    self.hold('approach_retry'); return True
                self.hold('blocked_manual_reposition'); return True
            goal_gap=max(desired,1.5) if kind=='approach' else desired
            self.candidates=candidate_goals(robot,target,goal_gap,False if kind=='approach' else yielding,self.axis)
        point=self.candidates.pop(0)
        self.n.get_logger().info(f'V2.2: candidate {self.attempts+1}: odom ({point[0]:.2f}, {point[1]:.2f})')
        if self.planner.request(point):
            self.attempts+=1; self.hold('approach_planning' if kind=='approach' else 'detour_planning')
        else:
            self.attempts+=1; self.retry_after=sim+2.; self.hold('planner_or_tf_unavailable')
        return True

    def tick(self,now,sim,dt):
        from std_msgs.msg import Float32,String
        n=self.n
        if dt>0.: self.last_progress_wall=now
        if not all(n.fresh(item,now,sim) for item in (n.robot,n.target,n.scans.get('2d'),n.scans.get('3d'))):
            self.clear_route(); n.still_since=None; self.hold('waiting_for_fresh_odom_and_scans'); return
        if any(n.active.values()):
            self.clear_route(); n.still_since=None; self.hold('canceling_nav2_goal'); return
        robot,target=n.robot[0],n.target[0]; d=gap_to(robot,target); desired=n.gap_set
        msg=Float32(); msg.data=d; n.distance_pub.publish(msg)
        state=self.patrol_state(now,sim)
        yielding=state=='yielding'; speed=math.hypot(target[2],target[3])
        if n.auto_standby and self.kind!='yield' and self.wait_pass_since is None and state=='task_pause' and .90<=d<=desired+.15 and speed<.04:
            if n.still_since is None: n.still_since=sim
            elif sim-n.still_since>=3.:
                n.on_mode(String(data='standby'))
                if n.get_parameter('auto_resume').value: self.resume.arm()
                n.reason='target_stopped_3_sim_seconds'; n.report(force=True); return
        else: n.still_since=None
        front=any(n.scans[k][0][0] for k in ('2d','3d'))
        near=any(n.scans[k][0][1] for k in ('2d','3d'))
        close=d<=max(.90,desired-.05)
        recovering=yielding and d<=desired-.03
        if d<.90 or (close and not yielding):
            self.clear_route(); self.blocked_since=None; self.attempts=0
            self.hold('target_too_close'); return
        # Long-range auto-approach: when the selected target is > 5.0 m away,
        # plan a path to the target using Risk-Aware A* and navigate there,
        # then seamlessly switch to Follow-Me PID once within 5.0 m.
        if d>5.:
            if dt<=0.:
                self.hold('waiting_for_clock_tick'); return
            if self.path and self.kind=='approach':
                moved=math.hypot(target[0]-self.anchor[0],target[1]-self.anchor[1])>2.5
                pos,t0=self.progress
                if math.hypot(robot[0]-pos[0],robot[1]-pos[1])>.10 or abs(wrap(robot[2]-pos[2]))>.15:
                    self.progress=(robot,sim); t0=sim
                if moved or sim-t0>6. or sim-self.route_since>30.:
                    self.clear_route(); self.attempts=0; self.retry_after=sim+.3
                    self.hold('approach_replan'); return
                v,w,self.index,reason=route_command(robot,self.path,self.index,max_speed=.45,max_w=.90)
                if reason=='route_done':
                    self.clear_route(); self.attempts=0; self.hold('approach_complete'); return
                if near or (front and v>0.):
                    v=0.
                    reason='approach_align_avoid'
                self.command(v,w,reason if reason!='detour_following' else 'approaching_target',dt,False if v==0. else front,False,accel=.45); return
            self.plan_tick(robot,target,desired,sim,False,kind_override='approach'); return
        # Once within 5.0 m, cancel any long-range approach and transition to normal Follow-Me.
        if self.kind=='approach':
            self.clear_route(); self.blocked_since=None; self.attempts=0
        if near:
            self.clear_route(); self.hold('obstacle_stop_near'); return
        if state in ('waiting_odom','unknown'):
            self.clear_route(); self.hold('target_waiting_odom' if state=='waiting_odom' else 'target_waiting_patrol_state'); return
        if self.last_progress_wall is None or now-self.last_progress_wall>=1.5:
            self.hold('simulation_paused'); return
        # A yielding walker may resume before the detour endpoint is reached.
        # Hold and let them pass instead of immediately chasing into their lane.
        if self.kind=='yield' and not yielding:
            self.clear_route(); self.blocked_since=None; self.attempts=0
            self.wait_pass_since=sim
        if self.wait_pass_since is not None:
            if state=='moving' and walker_has_passed(robot,target,self.axis):
                self.wait_pass_since=None; self.blocked_since=None; self.attempts=0
                self.hold('yield_passed_resume'); return
            if yielding and sim-self.wait_pass_since>=5.:
                self.wait_pass_since=None; self.blocked_since=sim; self.attempts=0
            else:
                self.hold('waiting_for_walker_to_pass' if sim-self.wait_pass_since<15. else 'blocked_manual_reposition'); return
        kind='yield' if yielding else 'wall'
        if self.kind and self.kind!=kind:
            self.clear_route(); self.blocked_since=None; self.attempts=0
        if dt<=0.:
            # Retain only the last validated command briefly while simulation
            # clock is unchanged. Freshness, near, gap and clock watchdogs above
            # still apply. Revalidate active route against latest target.
            remaining=self.path[self.index:]
            safe_route=route_safe(remaining,robot,target,desired,yielding)
            if recovering and n.last_v>0. and not forward_away(robot,target): safe_route=False
            if (front and n.last_v>0.) or (yielding and not safe_route) or (self.path and not safe_route):
                self.hold('obstacle_stop' if front else 'target_yielding' if yielding else 'detour_target_changed')
            else: n.reason='waiting_for_clock_tick'
            return
        if self.path:
            moved=math.hypot(target[0]-self.anchor[0],target[1]-self.anchor[1])>.65
            pos,t0=self.progress
            if math.hypot(robot[0]-pos[0],robot[1]-pos[1])>.10 or abs(wrap(robot[2]-pos[2]))>.15:
                self.progress=(robot,sim); t0=sim
            if moved or sim-t0>6. or sim-self.route_since>18.:
                self.path=[]; self.index=0; self.anchor=None; self.route_since=None; self.progress=None
                self.retry_after=sim+.5; self.hold('detour_replan'); return
            fast_yield=self.kind=='yield' and not recovering
            v,w,self.index,reason=route_command(
                robot,self.path,self.index,
                max_speed=.42 if fast_yield else .22,
                max_w=.80 if fast_yield else .45,
            )
            if reason=='route_done':
                was_yield=self.kind=='yield'
                self.clear_route(); self.blocked_since=None
                if was_yield:
                    self.wait_pass_since=sim
                else:
                    self.attempts=0
                self.hold('detour_complete'); return
            if not route_safe(self.path[self.index:],robot,target,desired,yielding):
                self.clear_route(); self.hold('detour_target_changed'); return
            if recovering:
                # Only forward motion directed away from the current target;
                # never reverse, and keep the scan gates in command().
                if v>0. and not forward_away(robot,target): v=0.
                v=min(v,.12)
                if v>0.: w=0.  # do not curve toward the walker during close recovery
                reason='close_recovery_align' if v==0. else 'close_recovery_moving'
            self.command(v,w,reason,dt,front,near,accel=.45 if fast_yield else .30); return
        if self.kind and (self.planner.pending or self.planner.result is not None or self.candidates):
            self.plan_tick(robot,target,desired,sim,yielding); return
        if yielding:
            # Start stepping aside / repositioning behind the walker immediately
            # instead of staring at each other for 5 seconds.
            if self.blocked_since is None: self.blocked_since=sim
            self.plan_tick(robot,target,desired,sim,True)
            return
        v,w,reason=direct_command(robot,target,desired,dt,self.pid)
        if front and v>0.:
            if self.blocked_since is None: self.blocked_since=sim
            if sim-self.blocked_since>=5. and d>desired+.10:
                self.plan_tick(robot,target,desired,sim,False)
            else: self.hold('obstacle_stop')
            return
        self.blocked_since=None; self.attempts=0; self.clear_route()
        self.command(v,w,reason,dt,front,near)
