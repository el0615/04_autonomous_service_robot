#!/usr/bin/env python3
"""P4 DN015 — warehouse v7.1. Standalone ROS 2 node for the isolated Isaac Sim graph.
No action clients or Twist publishers. Exclusive use of /speed_limit during navigation.
"""
import argparse
import csv
import math
import signal
import sys
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

PERCENT = 70.0
PREVIEW = 2.2
ENTER_DEG, CLEAR_DEG = 35., 14.
EXIT_TRAVEL = 3.0  # m after the last significant turn, calibrated for P4
PLAN_AGE = 1.8
NODE = 'p4_corner_speed'


@dataclass(frozen=True)
class Shape:
    bend: float       # signed largest heading excursion, including S bends
    heading: float    # last chord, radians
    remaining: float
    offset: float


class Route:
    """Project onto segments, then sample four equally spaced chords by arclength."""
    def __init__(self, xy):
        a = np.asarray(xy, dtype=float)
        if a.ndim != 2 or a.shape[1] != 2 or len(a) < 2 or not np.isfinite(a).all():
            raise ValueError('invalid map path')
        self.p = a[np.r_[True, np.linalg.norm(np.diff(a, axis=0), axis=1) > 1e-6]]
        self.d = np.diff(self.p, axis=0)
        self.length = np.linalg.norm(self.d, axis=1)
        if not len(self.length) or np.any(self.length < 1e-8):
            raise ValueError('degenerate path')
        self.s = np.r_[0., self.length.cumsum()]
        self.progress = None

    def at(self, x, y):
        v = np.array([x, y]) - self.p[:-1]
        fraction = np.clip(np.sum(v*self.d, axis=1) / self.length**2, 0., 1.)
        dist = np.linalg.norm(v - self.d*fraction[:, None], axis=1)
        pos = self.s[:-1] + fraction*self.length
        # Prefer the first branch at crossings. A new /plan resets this cursor.
        if self.progress is not None:
            dist[(pos < self.progress-.35) | (pos > self.progress+1.5)] = np.inf
        best = float(dist.min())
        if not math.isfinite(best) or best > .45:
            return None
        i = int(np.argmin(dist))
        ties = np.flatnonzero((dist <= best+.025) & (pos < pos[i]-.55))
        if ties.size:
            i = int(ties[0])
        self.progress = float(pos[i])
        left = float(self.s[-1]-pos[i])
        if left < .85:  # a short terminal path cannot prove a clear exit
            return None
        span = min(PREVIEW, left)
        samples = pos[i] + np.linspace(0., span, 5)
        chords = np.diff([np.interp(samples, self.s, col) for col in self.p.T], axis=1)
        h = np.unwrap(np.arctan2(chords[1], chords[0]))
        # A tight hairpin can collapse a chord. Keep the speed cap in that case.
        if np.linalg.norm(chords, axis=0).min() < span/8:
            bend = 180.
        else:
            bend = np.degrees(h.max() - h.min())
            if h.argmax() < h.argmin():
                bend = -bend
        return Shape(float(bend), float(h[-1]), left, float(dist[i]))


class Gate:
    """Input times are seconds of Isaac simulation time, never wall time."""
    def __init__(self):
        self.limited = False
        self.last = None
        self.reset_window()

    def reset_window(self):
        self.enter = self.clear = None
        self.travel = 0.

    def update(self, t, shape, yaw, vx, wz):
        dt = 0 if self.last is None else t-self.last
        self.last = t
        if dt < 0 or dt > .25:
            self.reset_window()
            dt = 0
        if shape is None or not all(map(math.isfinite, (t, yaw, vx, wz))):
            self.reset_window()
            return
        a = abs(shape.bend)
        if not self.limited:
            if a < ENTER_DEG:
                self.enter = None
                return
            if self.enter is None:
                self.enter = t
            if t-self.enter >= .10-1e-6:
                self.limited = True
                self.reset_window()
                return 'limit'
            return
        # Merge adjacent bends. Integrate forward odometry, not jumps in map TF.
        if a >= CLEAR_DEG or abs(wz) >= .35 or vx < -.02:
            self.reset_window()
            return
        self.travel += max(0., min(1.1, vx))*dt
        heading_error = abs(math.remainder(yaw-shape.heading, 2*math.pi))
        if (self.travel < EXIT_TRAVEL or abs(wz) >= .18 or vx < .06
                or heading_error > math.radians(25) or shape.remaining < 1.0):
            self.clear = None
            return
        if self.clear is None:
            self.clear = t
        if t-self.clear >= .15-1e-6:
            self.limited = False
            self.reset_window()
            return 'release'


def seconds(st):
    return st.sec + st.nanosec*1e-9


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def project(od, transforms):
    """Interpolate map to odom at odom stamp, including AMCL future dating."""
    t, x, y, yaw = od[:4]
    if len(transforms) == 0 or transforms[0][0] > t or transforms[-1][0] < t-.10:
        return
    a = np.asarray(transforms)
    j = np.searchsorted(a[:, 0], t, side='right')
    if 0 < j < len(a) and a[j,0]-a[j-1,0] > .30:
        return
    u, v, h = (np.interp(t, a[:, 0], col)
               for col in (a[:,1], a[:,2], np.unwrap(a[:,3])))
    c, s = math.cos(h), math.sin(h)
    return (u+c*x-s*y, v+s*x+c*y, h+yaw)


class Session:
    """State shared between the ROS callbacks and tests. Single-threaded executor."""
    def __init__(self):
        self.gate = Gate()
        self.clock = None
        self.od = None
        self.tf = deque(maxlen=300)
        self.route = None
        self.plan_time = -math.inf
        self.rx = {}
        self.active = False
        self.idle_at = None
        self.last = -math.inf
        self.block = ''
        self.pending = {}
        self.held = False
        self.fault = ''
        self.event = ''
        self.shape = self.pose = None
        self.vnav = None
        self.resume = False

    def speed_input(self, m):
        key = (m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id,
               m.percentage, m.speed_limit)
        if self.pending.pop(key, None) is None:
            self.fault = 'External /speed_limit detected. Yielding control without a reset.'

    def on_clock(self, m):
        t = seconds(m.clock)
        if self.clock is not None and t < self.clock-1e-4:
            self.fault = 'Simulation clock reset. Restart navigation and this node.'
        if t != self.clock:
            self.rx['clock'] = time.monotonic()
        self.clock = t

    def on_odom(self, m):
        if (m.header.frame_id.lstrip('/') != 'odom'
                or m.child_frame_id.lstrip('/') != 'chassis_link'):
            return
        p, v = m.pose.pose, m.twist.twist
        od = (seconds(m.header.stamp),p.position.x,p.position.y,
              yaw_of(p.orientation),v.linear.x,v.angular.z)
        if all(map(math.isfinite, od)) and (not self.od or od[0]>self.od[0]):
            self.od = od
            self.rx['odom'] = time.monotonic()

    def on_tf(self, m):
        for tr in m.transforms:
            if (tr.header.frame_id.lstrip('/')=='map'
                    and tr.child_frame_id.lstrip('/')=='odom'):
                p = tr.transform.translation
                row = (seconds(tr.header.stamp),p.x,p.y,yaw_of(tr.transform.rotation))
                if all(map(math.isfinite,row)) and (not self.tf or row[0]>self.tf[-1][0]):
                    self.tf.append(row)
                    self.rx['tf'] = time.monotonic()

    def on_status(self, m):
        # Only FollowPath drives MPPI, including goals originating in RViz or a BT.
        active = any(s.status in (1,2,3) for s in m.status_list)
        if active != self.active:
            self.idle_at = None
            self.gate.reset_window()
            self.resume = active and self.gate.limited
            if not active:
                self.route = None
            print('[FOLLOW_PATH]', 'active' if active else 'ended', flush=True)
        self.active = active

    def on_plan(self, m):
        self.route = None
        if self.clock is None or m.header.frame_id.lstrip('/') != 'map':
            return
        stamp = seconds(m.header.stamp)
        if stamp and not -.2 <= self.clock-stamp <= PLAN_AGE:
            return
        if any(p.header.frame_id.lstrip('/') not in ('','map') for p in m.poses):
            return
        try:
            self.route = Route([(p.pose.position.x,p.pose.position.y) for p in m.poses])
            self.plan_time = min(self.clock, stamp or self.clock)
        except ValueError:
            pass

    def sensor_issue(self):
        now = time.monotonic()
        for k in ('clock','odom','tf'):
            if now-self.rx.get(k,-math.inf) > .60:
                return 'stale '+k
        if abs(self.clock-self.od[0]) > .20:
            return 'clock/odom skew'
        if project(self.od, self.tf) is None:
            return 'TF coverage'
        return ''

    def tick(self):
        self.event = ''
        self.shape = None
        self.pose = None
        if self.block or self.fault:
            self.gate.reset_window()
            self.idle_at = None
            return
        t, x, y, h, vx, wz = self.od
        if t-self.last < .049:
            return
        self.last = t
        self.pose = project(self.od, self.tf)
        if self.resume:
            self.resume = False
            self.event = "resume_limit"
            return
        if not self.active:
            if abs(vx) > .02 or abs(wz) > .05:
                self.idle_at = None
            elif self.idle_at is None:
                self.idle_at = t
            elif self.gate.limited and t-self.idle_at >= .50:
                self.gate = Gate()
                self.event = 'idle_release'
            return
        self.idle_at = None
        if self.route is not None and -.2 <= t-self.plan_time <= PLAN_AGE:
            self.shape = self.route.at(*self.pose[:2])
        self.event = self.gate.update(t,self.shape,self.pose[2],vx,wz) or ''


PARAMS = {
    'use_sim_time': True,
    'FollowPath.plugin': 'nav2_rotation_shim_controller::RotationShimController',
    'FollowPath.primary_controller': 'nav2_mppi_controller::MPPIController',
    'FollowPath.vx_max': 1.0,
    'FollowPath.rotate_to_heading_once': True,
    'FollowPath.rotate_to_goal_heading': False,
}


def graph_problem(node, pub):
    dest = node.get_subscriptions_info_by_topic('/cmd_vel')
    drives = [e for e in dest if 'differential_controller_ros2_subscribe_twist' in e.node_name]
    if len(drives)!=1 or drives[0].topic_type!='geometry_msgs/msg/Twist':
        return 'Isaac Sim Twist subscriber'
    if any(e not in drives and 'rosbag2' not in e.node_name and
           not e.node_name.startswith('_ros2cli') for e in dest):
        return 'unknown /cmd_vel subscriber'
    src = node.get_publishers_info_by_topic('/odom')
    if len(src)!=1 or 'Odometry_Graph' not in src[0].node_name:
        return 'Isaac Sim odometry publisher'
    if not any(e.node_name=='collision_monitor' for e in node.get_publishers_info_by_topic('/cmd_vel')):
        return 'collision_monitor publisher'
    sub = node.get_subscriptions_info_by_topic('/speed_limit')
    controllers = [e for e in sub if e.node_name=='controller_server'
                   and e.topic_type=='nav2_msgs/msg/SpeedLimit']
    if len(controllers)!=1 or (pub is not None and pub.get_subscription_count()<2):
        return 'controller_server /speed_limit subscription'
    sources = [e.node_name for e in node.get_publishers_info_by_topic('/speed_limit')]
    if any(n not in (NODE,'route_server') for n in sources) or sources.count(NODE)>int(pub is not None):
        return 'conflicting /speed_limit publisher'
    if not node.count_publishers('/follow_path/_action/status'):
        return 'FollowPath action status'
    if not node.count_publishers('/plan'):
        return 'planner /plan publisher'
    return ''


def main(mode):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rcl_interfaces.srv import GetParameters
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.msg import SpeedLimit
    from geometry_msgs.msg import Twist
    from action_msgs.msg import GoalStatusArray
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from nav_msgs.msg import Odometry, Path as Plan
    import zipfile

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(NODE)
    s = Session()
    stopping = False
    def stop(*_):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription
    sub(Clock,'/clock',s.on_clock,qos)
    sub(Odometry,'/odom',s.on_odom,qos)
    sub(TFMessage,'/tf',s.on_tf,qos)
    sub(Plan,'/plan',s.on_plan,qos)
    sub(GoalStatusArray,'/follow_path/_action/status',s.on_status,latched)
    sub(Twist,'/cmd_vel_nav',lambda m:setattr(s,'vnav',m.linear.x),qos)
    sub(SpeedLimit,'/speed_limit',s.speed_input,10)
    pub = node.create_publisher(SpeedLimit,'/speed_limit',10) if mode=='run' else None

    def spin():
        rclpy.spin_once(node,timeout_sec=.01)

    def call(kind, name, req):
        service = node.create_client(kind,name)
        try:
            if not service.wait_for_service(timeout_sec=4.):
                raise RuntimeError('Service unavailable '+name)
            future = service.call_async(req)
            until = time.monotonic()+5.
            while not future.done():
                if stopping or time.monotonic()>until:
                    raise RuntimeError('Request interrupted or timed out '+name)
                spin()
            return future.result()
        finally:
            node.destroy_client(service)

    def check_config():
        inactive = []
        for name in ('controller_server','planner_server','bt_navigator',
                     'velocity_smoother','collision_monitor','amcl'):
            response = call(GetState,'/'+name+'/get_state',GetState.Request())
            if response.current_state.id != 3:
                inactive.append(name)
        if inactive:
            return 'inactive: '+', '.join(inactive)
        vals = call(GetParameters,'/controller_server/get_parameters',
                    GetParameters.Request(names=list(PARAMS))).values
        if len(vals)!=len(PARAMS):
            raise RuntimeError('Incomplete controller configuration')
        for (name,expected),val in zip(PARAMS.items(),vals):
            typ,attr = {bool:(1,'bool_value'),float:(3,'double_value'),
                        str:(4,'string_value')}[type(expected)]
            if val.type!=typ or getattr(val,attr)!=expected:
                raise RuntimeError(f'Expected {name}={expected}')

    def publish():
        issue = graph_problem(node,pub) or s.sensor_issue() or s.fault
        if issue:
            raise RuntimeError('Transition blocked: '+issue)
        value = PERCENT if s.gate.limited else 0.
        if not value and not s.held:
            raise RuntimeError('Cannot clear an unowned limit')
        msg = SpeedLimit()
        msg.percentage = True
        msg.speed_limit = value
        msg.header.frame_id = 'map'
        sec, ns = divmod(round(s.clock*1e9),10**9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, ns
        s.pending[(sec,ns,'map',True,value)] = time.monotonic()
        s.held = True
        pub.publish(msg)
        while s.pending and not s.fault:
            if time.monotonic()-min(s.pending.values()) > 1.:
                raise RuntimeError('Missing speed limit echo')
            spin()
        if s.fault:
            raise RuntimeError(s.fault)
        s.held = bool(value)

    stream = None
    try:
        start = time.monotonic()
        stable = None
        next_check = start
        note = ''
        print(f'[INIT] v7.1 {mode} | waiting for Isaac Sim and Nav2',flush=True)
        while not stopping:
            spin()
            if s.fault:
                raise RuntimeError(s.fault)
            now = time.monotonic()
            if now < next_check:
                continue
            next_check = now+.2
            issue = graph_problem(node,pub) or s.sensor_issue()
            if issue:
                stable = None
                if issue!=note:
                    print('[WAIT]',issue,flush=True)
                    note = issue
            elif stable is None:
                stable = now
            elif now-stable>=1.2:
                issue = check_config()
                if not issue:
                    break
                stable = now
                if issue!=note:
                    print('[WAIT]',issue,flush=True)
                    note = issue
            if now-start>100:
                raise RuntimeError('Not ready: '+issue)
        if stopping:
            return
        if s.fault or s.sensor_issue() or graph_problem(node,pub):
            raise RuntimeError(s.fault or 'Graph or sensors changed during startup')
        if s.active:
            raise RuntimeError('Finish the current goal before startup')
        since = None
        until = time.monotonic()+10.
        while not stopping:
            spin()
            if s.active or s.fault or s.sensor_issue():
                raise RuntimeError(s.fault or s.sensor_issue() or 'FollowPath already active')
            if abs(s.od[4])>.02 or abs(s.od[5])>.05:
                since = None
            elif since is None:
                since = s.od[0]
            elif s.od[0]-since>=.35:
                break
            if time.monotonic()>until:
                raise RuntimeError('No stable standstill before startup')
        if stopping:
            return
        print(f'[READY] {mode} | P4 Isaac Sim | 70% | waiting for FollowPath',flush=True)
        if mode=='check':
            return
        root = Path.home()/'Projects/04_autonomous_service_robot/results/dn015/corner_warehouse_v71'
        root.mkdir(parents=True,exist_ok=True)
        path = root / ('DN015_Warehouse_'+mode+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
        stream = path.open('x', newline='')
        writer = csv.writer(stream)
        writer.writerow(['odom_s','active','x_map','y_map','yaw_rad','vx','wz','last_vx_nav',
                         'bend_deg','path_distance_m','clear_m','limited','event','mode'])
        print('[LOG]',path,flush=True)
        graph = note = ''
        next_check = 0.
        last_flush = last_msg = 0.
        while not stopping:
            spin()
            now = time.monotonic()
            if s.fault:
                raise RuntimeError(s.fault)
            if now >= next_check:
                graph = graph_problem(node,pub)
                next_check = now+.4
                if 'conflicting' in graph:
                    raise RuntimeError(graph)
            if now-last_flush>1.:
                stream.flush()
                last_flush = now
            s.block = graph or s.sensor_issue()
            if s.block!=note:
                print('[HOLD] '+s.block if s.block else '[RESUME] data ready',flush=True)
                note = s.block
            s.tick()
            if s.pose is None or not (s.active or s.gate.limited or s.event):
                continue
            sh = s.shape
            data = [s.od[0],int(s.active),*s.pose,*s.od[4:],s.vnav,
                    sh.bend if sh else None,sh.offset if sh else None,
                    s.gate.travel,int(s.gate.limited),s.event,mode]
            writer.writerow(data)
            if s.event:
                stream.flush()
                if pub is not None:
                    publish()
                print('[SPEED]' if pub is not None else '[OBSERVE]',s.event,
                      f'{PERCENT if s.gate.limited else 0:g}% | xy=({data[2]:.2f},{data[3]:.2f})',
                      flush=True)
            if now-last_msg>1.:
                bend = f'{sh.bend:+.1f}' if sh else 'n/a'
                print(f'[TRACK] bend={bend} deg  vx={data[5]:.3f}  wz={data[6]:+.3f}  '
                      f'limit={s.gate.limited}',flush=True)
                last_msg = now
    finally:
        if s.held:
            print('[LIMIT UNCONFIRMED] No blind reset. End the goal, stop and restart Nav2 '
                  'before the next run.',file=sys.stderr,flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
        if stream:
            stream.close()
            with zipfile.ZipFile(path.with_suffix('.zip'),'x',zipfile.ZIP_DEFLATED) as z:
                z.write(path,path.name)
                z.write(__file__,Path(__file__).name)
            print('[ZIP]',path.with_suffix('.zip'))


if __name__=='__main__':
    import fcntl
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',nargs='?',default='check',choices=['check','observe','run'])
    args = parser.parse_args()
    try:
        with (Path.home()/'.p4_corner_speed.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            main(args.mode)
    except BlockingIOError:
        sys.exit('[STOP] Already running. Use only one instance.')
    except (RuntimeError,ImportError) as err:
        sys.exit('[STOP] '+str(err))
