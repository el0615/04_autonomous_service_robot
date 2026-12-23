#!/usr/bin/env python3
"""DN016. Passive action status observer. Never sends goals, cancels or velocities."""
import csv
import sys
import signal
import time
from pathlib import Path
from datetime import datetime
import zipfile
from functools import partial

ACTIONS = ('navigate_to_pose','navigate_through_poses','compute_path_to_pose',
           'compute_path_through_poses','follow_path','spin','backup',
           'wait','drive_on_heading','smooth_path')
LABEL = ('UNKNOWN','ACCEPTED','EXECUTING','CANCELING','SUCCEEDED','CANCELED','ABORTED')


class Trace:
    def __init__(self,writer):
        self.writer = writer
        self.prev = {}
        self.clock = None
        self.writer.writerow(['elapsed_wall_s','sim_s','source','id','state','detail'])
        self.start = time.monotonic()

    def log(self,source,uid,state,detail=''):
        self.writer.writerow([round(time.monotonic()-self.start,4),self.clock,source,uid,state,detail])
        print('[BT]',self.clock,source,uid[:8],state,detail,flush=True)

    def status(self,name,msg):
        for item in msg.status_list:
            uid = bytes(item.goal_info.goal_id.uuid).hex()
            key = (name,uid)
            if self.prev.get(key)==item.status:
                continue
            tag = 'first_seen' if key not in self.prev else 'transition'
            self.prev[key] = item.status
            self.log(name,uid,LABEL[item.status] if 0<=item.status<len(LABEL) else 'UNKNOWN',tag)

    def on_clock(self,msg):
        self.clock = round(msg.clock.sec + msg.clock.nanosec*1e-9,6)

    def speed(self,msg):
        self.log('speed_limit','',str(msg.speed_limit),'percent' if msg.percentage else 'm/s')

    def bt(self,msg):
        for e in msg.event_log:
            self.log('bt_node',e.node_name,e.current_status,e.previous_status)


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from action_msgs.msg import GoalStatusArray
    from nav2_msgs.msg import SpeedLimit
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('p4_bt_trace')
    directory = Path.home()/'Projects/04_autonomous_service_robot/results/dn016'
    directory.mkdir(exist_ok=True,parents=True)
    file = directory/('DN016_trace_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    stop = False
    def halt(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    qos = QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT)
    status_qos = QoSProfile(depth=30,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    try:
        with file.open('x',newline='') as fp:
            tr = Trace(csv.writer(fp))
            node.create_subscription(Clock,'/clock',tr.on_clock,qos)
            node.create_subscription(SpeedLimit,'/speed_limit',tr.speed,10)
            for key in ACTIONS:
                node.create_subscription(GoalStatusArray,'/'+key+'/_action/status',
                                         partial(tr.status,key),status_qos)
            try:
                from nav2_msgs.msg import BehaviorTreeLog
            except ImportError:
                print('[INFO] Action status only')
            else:
                node.create_subscription(BehaviorTreeLog,'/behavior_tree_log',tr.bt,qos)
            print('[LISTENING]',file,'| first_seen may include old goals')
            ready = False
            t0 = time.monotonic()
            while not stop:
                rclpy.spin_once(node,timeout_sec=.1)
                if time.monotonic()-t0>=1.:
                    fp.flush()
                    t0 = time.monotonic()
                    if not ready:
                        missing = [key for key in ('navigate_to_pose','compute_path_to_pose','follow_path')
                                   if not node.count_publishers('/'+key+'/_action/status')]
                        if not missing and tr.clock is not None:
                            ready = True
                            tr.log('observer','','READY','send new RViz goal now')
                        else:
                            print('[WAIT]',missing,'clock',tr.clock)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if file.exists():
            with zipfile.ZipFile(file.with_suffix('.zip'),'x',zipfile.ZIP_DEFLATED) as z:
                z.write(file,file.name)
                z.write(__file__,Path(__file__).name)
            print('[ZIP]',file.with_suffix('.zip'))


if __name__=='__main__':
    main()
