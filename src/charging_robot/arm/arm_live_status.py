"""Read-only display. The arm adapter and the camera lock are independent."""
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path.home()/'charging_socket_vision/results/realtime_runs'
TOPIC = '/charge_robot/trajectory_adapter_status'


def read_json(path):
    try:
        data=json.loads(path.read_text())
        return data if isinstance(data,dict) else {}
    except (OSError,ValueError):
        return {}


def recovery(status):
    """Give a hint only for a matching, confirmed scan stop. Never clear a lock."""
    goal=status.get('goal_id')
    if not (goal and status.get('last_stop_ok') is True and status.get('quiescent') is True
            and not status.get('busy') and not status.get('streaming') and not status.get('inflight')
            and not status.get('feed_error')):
        return 'check'
    cycle=read_json(ROOT/'workflow_cycle.json')
    pending=cycle.get('scan_unlock_pending') or {}
    stop=pending.get('stop') or {}
    if (cycle.get('status')=='home_ready' and stop.get('goal_id')==goal
            and stop.get('stop_epoch')==status.get('stop_epoch')):
        return 'disable'
    for p in sorted(ROOT.glob('view-trial-*.json'),reverse=True,key=lambda f:f.stat().st_mtime_ns):
        trial=read_json(p)
        if trial.get('procedure')!='stationary_scan_v2' or trial.get('ready_for_test'):
            break
        if trial.get('outcome')=='not_sent' and trial.get('legs')==[] and 'stop' not in trial:
            continue
        stop=trial.get('stop') or {}
        adapter=(stop.get('actual_confirmation') or {}).get('adapter') or {}
        if (stop.get('confirmed') is True and adapter.get('goal_id')==goal
                and adapter.get('stop_epoch')==status.get('stop_epoch')):
            return 'home'
        break
    return 'check'


class Heartbeat:
    def __init__(self):
        self.data={}
        self.at=self.last_change=-1.
        self.last_lock=None
        self.token=None

    def receive(self,msg):
        try:
            d=json.loads(msg.data)
        except ValueError:
            d={}
        if not isinstance(d,dict) or d.get('protocol')!=4 or type(d.get('stop_latched'))!=bool:
            self.data={}
            return
        self.data=d
        self.at=time.monotonic()
        token=d.get('source_token')
        if (isinstance(token,list) and len(token)==2 and token[0] and type(token[1])==int
                and token!=self.token):
            self.last_change=self.at if (self.token and token[0]==self.token[0]
                                         and token[1]>self.token[1]) else -1.
            self.token=token
        if d['stop_latched']:
            self.last_lock=d.get('goal_id')

    def status(self, publishers):
        now=time.monotonic()
        if not publishers:
            if self.last_lock:
                receipt=read_json(ROOT/'workflow_cycle.json').get('scan_unlocked') or {}
                if receipt.get('goal_id')==self.last_lock:
                    return 'released','check'
            return 'inactive','check'
        if publishers!=1 or not self.data or not 0<=now-self.at<=.5:
            return 'unknown','check'
        if self.data['stop_latched']:
            return 'locked',recovery(self.data)
        if (self.data.get('feed_error') or not self.token or self.data.get('source_token')!=self.token
                or not 0<=now-self.last_change<=.5):
            return 'unknown','check'
        self.last_lock=None
        return 'unlocked','check'


def monitor():
    # Run outside the chassis ROS context. No services, device drivers or publishers.
    if os.getenv('ROS_DOMAIN_ID')!='67' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('wrong domain')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    parent=os.getppid()
    rclpy.init(args=[],domain_id=67)
    n=rclpy.create_node('panel_read_arm_lock_'+str(os.getpid()),
                       start_parameter_services=False,enable_rosout=False)
    hb=Heartbeat()
    n.create_subscription(String,TOPIC,hb.receive,qos_profile_sensor_data)
    def publish_display():
        protection,hint=hb.status(n.count_publishers(TOPIC))
        print(json.dumps(dict(at=time.monotonic(),protection=protection,recovery=hint)),flush=True)
    n.create_timer(.2,publish_display)
    try:
        while rclpy.ok() and os.getppid()==parent:
            rclpy.spin_once(n,timeout_sec=.2)
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class LiveStatus:
    def __init__(self,parent):
        from PyQt5 import QtCore
        self.logdir=parent.logdir
        self.data={}
        self.process=p=QtCore.QProcess(parent)
        env=QtCore.QProcessEnvironment.systemEnvironment()
        env.insert('ROS_DOMAIN_ID','67')
        env.insert('ROS_LOCALHOST_ONLY','1')
        p.setProcessEnvironment(env)
        p.readyReadStandardOutput.connect(self.receive)
        p.setStandardErrorFile(str(self.logdir/'arm-lock-monitor.log'))
        p.start(sys.executable,['-B',str(Path(__file__).resolve()),'--monitor'])
        parent.destroyed.connect(self.close)

    def close(self):
        if self.process.state():
            self.process.terminate()
            self.process.waitForFinished(600)

    def receive(self):
        while self.process.canReadLine():
            try:
                data=json.loads(bytes(self.process.readLine()))
                self.data=data if isinstance(data,dict) else {}
            except ValueError:
                self.data={}

    def read(self,invocation):
        now=time.monotonic()
        out={'protection':'unknown','icp':'idle'}
        if self.process.state() and 0<=now-self.data.get('at',-1)<=.5:
            out.update(self.data)
        if not invocation:
            return out
        status=read_json(self.logdir/('arm-tool-'+invocation+'.scan-status'))
        stage=status.get('icp')
        age=now-status.get('at',-1)
        lifetime={'home':23.,'ready':40.,'moving':20.,'recheck':5.,'locked':4.,'unlocked':30.,
                  'handoff':float('inf')}
        if status.get('invocation')==invocation and 0<=age<=lifetime.get(stage,-1):
            out.update(icp=stage,direction=status.get('direction'),contacts=status.get('contacts') is True)
            offset=status.get('offset_mm')
            if offset:
                out['forward_mm']=offset[2]
        else:
            out['icp']='unknown'
        return out


if __name__=='__main__' and sys.argv[1:]==['--monitor']:
    monitor()
