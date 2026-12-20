"""Recover only a confirmed stationary-scan stop, after an operator's home.

No motion or controller services.  The old adapter has no latch-reset API.
Gracefully retire that idle instance and leave bringup running.
"""
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import charge_workflow_state as workflow
from disconnect_arm import targets, check_feedback

CYCLE = workflow.ROOT / 'workflow_cycle.json'
PENDING = 'scan_unlock_pending'
ADAPTER = '/charge_robot/trajectory_adapter_status'
FEED = '/dobot_bringup_ros2/msg/FeedInfo'


def stop_key(a):
    proof = a['stop_evidence']
    if (not a['stop_latched'] or not a['quiescent'] or a['busy'] or a['streaming'] or a['inflight']
            or a['cancelled'] is not True or a['last_stop_ok'] is not True or a['feed_error']
            or not a['goal_id'] or not a['stop_epoch'] or proof['confirmed'] is not True
            or proof['stop_epoch'] != a['stop_epoch'] or proof['controller_res'] != 0
            or proof['source_token'][0] != a['source_token'][0]
            or (proof['inflight_at_request'] and proof.get('final_controller_res') != 0)):
        raise RuntimeError('停止未确认、适配器未静止或反馈异常')
    return {k:a[k] for k in ('goal_id','stop_epoch','stop_requested_monotonic','dispatch_count','stop_evidence')}


def scan_record(cycle, key):
    # A later attempt blocked by this very latch has its own cycle, but no goal.
    files = sorted(workflow.ROOT.glob('view-trial-*.json'), key=lambda p:p.stat().st_mtime_ns, reverse=True)
    for index, path in enumerate(files):
        r = json.loads(path.read_text())
        if (r.get('procedure') != 'stationary_scan_v2' or r.get('ready_for_test')
                or path.name != 'view-trial-'+r['invocation']+'.json'
                or (index == 0 and r['cycle_id'] != cycle['cycle_id'])
                or r['finished'] > cycle['updated_at']):
            break
        if r['outcome']=='not_sent' and r.get('legs')==[] and 'stop' not in r:
            continue
        stop = r.get('stop')
        if (r['outcome'] not in ('unconfirmed','endpoint_unconfirmed') or not stop
                or not r.get('legs') or 'submitted' not in r['legs'][-1]
                or any(leg.get('goal_id')==key['goal_id'] for leg in r['legs'][:-1])
                or stop['confirmed'] is not True or stop['status'] != 'stopped'
                or stop['controller_stop'].get('res') != 0 or stop['adapter_latch'].get('accepted') is not True
                or stop['actual_confirmation']['stable_source_frames'] < 3
                or not r['legs'][-1]['submitted'] <= key['stop_requested_monotonic'] <= stop['finished_monotonic']
                or stop_key(stop['actual_confirmation']['adapter']) != key):
            break
        return r['invocation']
    raise RuntimeError('当前停止锁没有匹配的固定扫描停稳记录')


def sample(node, guard, expected=None):
    import rclpy
    # ROS discovery on a new subscriber can take several seconds. This is
    # separate from the source and adapter freshness checks before release.
    start = time.monotonic()
    deadline = start+(8. if expected is None else 3.)
    waiting = expected is None
    first = guard.source.count
    stamp = guard.adapter_stamp
    heartbeats = 0
    first_tick = None
    while time.monotonic()<deadline:
        rclpy.spin_once(node, timeout_sec=.04)
        if waiting and time.monotonic()-start>1.:
            print('[扫描锁] 正在等待本次连接的机械臂和适配器反馈…',flush=True)
            waiting = False
        if guard.error or guard.adapter_error:
            raise RuntimeError(guard.error or guard.adapter_error)
        if stamp != guard.adapter_stamp:
            stamp = guard.adapter_stamp
            if not guard.adapter['stop_latched'] and expected is None:
                return None
            key = stop_key(guard.adapter)
            if expected is not None and expected != key:
                raise RuntimeError('复核期间停止记录改变')
            expected = key
            if first_tick is None:
                first_tick = guard.adapter['source_token'][1]
            heartbeats += 1
        if heartbeats >= 3 and guard.source.count-first >= 12:
            if node.count_publishers(FEED) != 1 or node.count_publishers(ADAPTER) != 1:
                raise RuntimeError('机械臂或适配器反馈来源不唯一')
            guard.source.check()
            guard.check_adapter()
            if (guard.source.session != guard.adapter['source_token'][0] or
                    guard.adapter['source_token'][1] <= first_tick or
                    guard.source.tick <= key['stop_evidence']['source_token'][1]):
                raise RuntimeError('停止后的控制器反馈会话不符')
            return key
    raise RuntimeError(f'连续反馈不足，机械臂 {guard.source.count-first} 帧，适配器 {heartbeats} 帧')


def at_home(guard, home, tolerance):
    rows = guard.samples[-12:]
    enabled = guard.feed['EnableStatus']
    for row in rows:
        if (row['EnableStatus'] != enabled or (enabled,row['robot_mode']) not in ((0,4),(1,5))
                or any(row[k] for k in ('RunningStatus','isRunQueuedCmd','DragStatus','JogStatus',
                                        'ErrorStatus','CollisionStates'))
                or max(map(abs,row['qd_actual'])) > .1
                or max(abs(q-t) for q,t in zip(row['q_actual'],home)) > tolerance):
            raise RuntimeError('未确认回位停稳或控制器异常')
    if any(max(j)-min(j) > .02 for j in zip(*(row['q_actual'] for row in rows))):
        raise RuntimeError('回位后关节仍在变化')
    if not enabled:
        check_feedback(guard,False)
    return not enabled


def ready(cycle, owners):
    if (cycle['status'] != 'home_ready' or json.loads(CYCLE.read_text()) != cycle
            or workflow.home_check() != 'clear' or workflow.pids('/home/nvidia/nova2_tools/view_trial.py')
            or any((workflow.ROOT/f).exists() for f in workflow.FILES if f.startswith('pending_'))
            or targets() != owners):
        raise RuntimeError('回位、退枪、执行任务或连接身份发生变化')


def recover(action, node, guard, owners, cycle, home, tolerance):
    key = sample(node,guard)
    if key is None:
        if action == 'disable':
            raise RuntimeError('回位时记录的锁已变化')
        return
    ready(cycle,owners)
    scan = scan_record(cycle,key)
    ticket = dict(scan=scan,stop=key,adapter=list(owners['adapter']),driver=list(owners['driver']))
    if action=='disable' and cycle.get(PENDING) != ticket:
        raise RuntimeError('与回位时确认的扫描停止记录不符')
    disabled = at_home(guard,home,tolerance)
    if action=='--check':
        print('只读复核',scan,'未使能',disabled,'停止目标',key['goal_id'],flush=True)
        return
    if not disabled:
        if action!='home':
            raise RuntimeError('未确认已取消使能')
        workflow.atomic(CYCLE,{**cycle,PENDING:ticket})
        print('[已回位] 扫描锁仍在。请确认负载安全后按正常流程取消使能，届时将复核解锁。')
        return

    parent, child, _ = owners['adapter']
    fd = os.pidfd_open(child)
    try:
        sample(node,guard,key)
        ready(cycle,owners)
        if not at_home(guard,home,tolerance):
            raise RuntimeError('使能状态已变化')
        guard.check_adapter()
        signal.pidfd_send_signal(fd,signal.SIGINT)
    finally:
        os.close(fd)
    deadline = time.monotonic()+5
    while time.monotonic()<deadline:
        if all(not Path('/proc',str(p)).exists() for p in (parent,child)):
            if targets()=={'driver':owners['driver']} and json.loads(CYCLE.read_text())==cycle:
                cycle.pop(PENDING,None)
                cycle['scan_unlocked'] = {'scan':scan,'goal_id':key['goal_id'],'time':time.time()}
                workflow.atomic(CYCLE,cycle)
                print('[扫描已解锁] 已回位、未使能，原机械臂连接保留。未重发动作。')
                return
            break
        time.sleep(.1)
    raise RuntimeError('未确认原适配器正常退出或连接发生变化，未强制关闭')


def main(action):
    if action not in ('home','disable','--check'):
        raise RuntimeError('无效的复核入口')
    if action!='--check' and (not sys.stdin.isatty() or
            not os.path.samefile('/proc/self/fd/9','/tmp/nova2_charge_workflow/command.lock')):
        raise RuntimeError('需要通过现场 charge_robot 终端操作')
    if os.environ.get('ROS_DOMAIN_ID')!='67' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('仅允许在本机机械臂隔离域处理扫描锁')
    cycle = json.loads(CYCLE.read_text())
    if action=='disable' and PENDING not in cycle:
        raise RuntimeError('回位时的扫描记录已失效')
    if action=='home':
        # Keep ordinary successful cycles off the ROS recovery path.
        latest = max(workflow.ROOT.glob('view-trial-*.json'),key=lambda p:p.stat().st_mtime_ns,default=None)
        if not latest:
            return
        last = json.loads(latest.read_text())
        if last.get('cycle_id')!=cycle['cycle_id'] or last.get('ready_for_test') is True:
            return
    owners = targets()
    if 'adapter' not in owners:
        if action=='home':
            return
        raise RuntimeError('未找到回位时的适配器')
    import rclpy
    from insertion_safety import FeedbackGuard
    from return_to_initial_pose import read_pose, JOINTS, TOLERANCE_DEG
    pose = read_pose()
    home = [math.degrees(pose[j]) for j in JOINTS]
    if not all(map(math.isfinite,home)):
        raise RuntimeError('初始角度无效')
    rclpy.init(args=[])
    node = rclpy.create_node('scan_home_check',enable_rosout=False,start_parameter_services=False)
    try:
        recover(action,node,FeedbackGuard(node),owners,cycle,home,TOLERANCE_DEG)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    try:
        main(sys.argv[1])
    except (OSError,RuntimeError,ValueError,KeyError,TypeError,IndexError) as exc:
        print('[扫描解锁未确认]',exc,'请现场核实，勿重复动作。',file=sys.stderr)
        sys.exit(6)
