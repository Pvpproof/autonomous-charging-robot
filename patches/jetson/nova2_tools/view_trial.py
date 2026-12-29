"""Operator-confirmed fixed scan from home. Does not create any charging plan or control the base."""
import json
import os
from pathlib import Path
import re
import select
import signal
import sys
import termios
import time

import numpy as np
import charge_workflow_state as workflow
from stable_pose_selection import atomic_json, matches_camera_lock, matrix
from view_scan import CoverageShortfall, ScanGate, depth_summary

sys.path.append('/home/nvidia/charging_navigation')
from view_base import require_base

ROOT = workflow.ROOT
FEED = workflow.ICP.with_name('view_observation.json')


def precheck():
    if (not sys.stdin.isatty() or os.environ.get('ROS_DOMAIN_ID')!='67' or
            os.environ.get('ROS_LOCALHOST_ONLY')!='1' or
            not re.fullmatch('[a-f0-9]{32}', os.environ.get('CHARGE_VIEW_INVOCATION',''))):
        raise RuntimeError('只允许本机隔离域内的面板观察终端')
    if workflow.home_check()!='clear':
        raise RuntimeError('退枪记录尚未确认，不能观察移动')
    workflow.assert_idle()
    return require_base(planning=True)


def check_cycle(expected=None, *, failed_home=None):
    cycle = json.loads((ROOT/'workflow_cycle.json').read_text())
    token = cycle['cycle_id']
    request = json.loads((ROOT/'latest_camera_plan_request.json').read_text())
    if (not token or cycle['status'] != 'started' or (expected and token != expected)
            or any(ROOT.joinpath(name).exists() for name in workflow.FILES if name.startswith('pending_'))
            or (request != failed_home if failed_home else request['status'] != 'invalid')):
        raise RuntimeError('充电周期变化或有旧轨迹，本轮取消')
    return token


def require_entry(integrated):
    state=json.loads(Path(os.environ['CHARGE_VIEW_BASE']).with_suffix('.json').read_text())
    if state.get('scan_test', False) is not integrated:
        raise RuntimeError('面板入口与本次扫描不一致，拒绝继续')


DIRECTION = {'left': '左前', 'forward': '正前', 'right': '右前'}
OBSERVATION_TIMEOUT_S = 20.


def show_status(view, stage, direction=None, offset=None, *, contacts=False):
    """Display only. A failed panel update must never interfere with a stop."""
    path = os.environ.get('CHARGE_VIEW_BASE')
    if path:
        try:
            atomic_json(Path(path).with_suffix('.scan-status'), dict(
                invocation=view.invocation, at=time.monotonic(), pid=os.getpid(), icp=stage,
                direction='center' if direction=='forward' else direction, offset_mm=offset, contacts=contacts))
        except OSError:
            pass


def check_approval(base, *, contacts=False):
    path = Path(os.environ['CHARGE_VIEW_BASE']).with_suffix('.scan-once')
    try:
        approval = json.loads(path.read_text())
    except (OSError, ValueError) as exc:
        raise RuntimeError('缺少本轮单段观察确认，不移动') from exc
    at = approval.get('approved_at')
    if (approval.get('kind')!='single_observation_130_150' or approval.get('identity')!=base
            or (contacts and approval.get('contact_hint') is not True)
            or type(at) not in (int,float) or not 0 <= time.monotonic()-at <= 45.):
        raise RuntimeError('单段观察确认已过期或底盘会话变化，不移动')
    return path,at


def consume_approval(base, *, contacts=False):
    path,at=check_approval(base,contacts=contacts)
    path.unlink()
    return at


def recover_home(base, request_id):
    """Only an unexecuted Home lock can return to the original view choice."""
    from view_scan import require_test_lock
    old=require_test_lock(ROOT)
    request_path=ROOT/'latest_camera_plan_request.json'
    req=json.loads(request_path.read_text())
    path,at=check_approval(base)
    ticket=json.loads(path.with_suffix('.test-step').read_text())
    if (not request_id or req.get('request_id')!=request_id or req.get('status')!='failed'
            or req.get('stage')!='camera' or req.get('unstable_home')!=old['invocation']
            or req.get('cycle_id')!=old['cycle_id'] or old['base_identity']!=base
            or old['lock_phase']!=0 or old['legs'] or old.get('home_recheck')
            or ticket.get('kind')!='panel_test' or ticket.get('stage')!='camera'
            or ticket.get('identity')!=base or ticket.get('approved_at')!=at):
        raise RuntimeError('本轮原位复核条件已改变，拒绝换位')
    check_cycle(old['cycle_id'],failed_home=req)
    # Retire the prior handoff before any new observations. Never reissue a ticket.
    atomic_json(request_path,dict(req,status='invalid'))
    (ROOT/('view-trial-'+old['invocation']+'.json')).unlink()
    return old


def confirm(axis, distance, poll):
    if not sys.stdin.isatty() or axis not in DIRECTION or distance not in range(50,131,10):
        return False
    token = 'S'+str(distance)
    print('仅限固定未通电样件。请现场核实整臂、枪体、支架和线缆沿途的净空，\n'
          '尤其检查镜头下方盲区；确认负载、实体急停可用，工作区无人。')
    termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
    print(token+' 仅授权本轮一段'+DIRECTION[axis]+'观察移动。')
    print('移动时只检查深度和状态，停稳后再做 ICP。不会自动插入、回位或重试。')
    print('确认移动才输入 '+token+' 再回车。直接回车、其他输入或 25 秒超时均取消。',flush=True)
    deadline = time.monotonic()+25
    while time.monotonic()<deadline:
        poll()
        if select.select([sys.stdin],[],[],0)[0]:
            return sys.stdin.readline() == token+'\n' and time.monotonic() < deadline
    return False


def abort_motion(node, report, error):
    report['cause'] = repr(error)
    # A second terminal interruption cannot pre-empt the cancellation/stop check.
    previous = {}
    try:
        for sig in (signal.SIGHUP,signal.SIGINT,signal.SIGTERM):
            previous[sig] = signal.signal(sig,signal.SIG_IGN)
        report['stop'] = node.stop()
    finally:
        for sig,handler in previous.items():
            signal.signal(sig,handler)


def dispatch(node, goal, monitor, duration, report, on_submit=None):
    """Exactly one submission. Do not wait for logging before attempting a stop."""
    from insertion_safety import wait_future
    monitor()
    try:
        if on_submit:
            on_submit()
        before=time.monotonic()
        node.pending_goal = node.action.send_goal_async(goal)
        node.active = wait_future(node, node.pending_goal, 2., monitor)
        node.pending_goal = None
        if time.monotonic()-before>2.:
            raise RuntimeError('观察轨迹接收超时')
        if not node.active.accepted:
            node.active = None
            report['outcome'] = 'rejected'
            raise RuntimeError('观察轨迹被拒绝')
        accepted=time.monotonic()
        result = wait_future(node, node.active.get_result_async(), duration+4., monitor)
        if time.monotonic()-accepted>duration+4.:
            raise RuntimeError('观察轨迹结果超时')
        if result.status != 4 or result.result.error_code != 0:
            raise RuntimeError('观察执行未通过，禁止重发')
        monitor()
        report['outcome'] = 'action_returned'
    except BaseException as error:
        if report.get('outcome')!='rejected':
            report['outcome']='unconfirmed'
            abort_motion(node,report,error)
        raise


def stopped_depth_report(n, base, session, view, report, fault, tick):
    """Inspect the same camera at a latched stop. No phase transition or planning."""
    stop=report.get('stop') or {}
    proof=stop.get('actual_confirmation') or {}
    adapter=proof.get('adapter') or {}
    if (stop.get('confirmed') is not True or stop.get('status')!='stopped'
            or stop.get('controller_stop',{}).get('res')!=0
            or stop.get('adapter_latch',{}).get('accepted') is not True
            or proof.get('stable_source_frames',0)<3 or adapter.get('stop_latched') is not True
            or not adapter.get('goal_id') or not report.get('legs')
            or 'submitted' not in report['legs'][-1] or fault.row['phase']!=1):
        return
    data=report['recapture']=dict(diagnostic_only=True,status='collecting',samples=[],
        trigger=depth_summary(fault.row),required_mm=fault.floor)
    print('[保护停稳]',str(fault),'保留停止锁，只重采深度，不自动续跑。',flush=True)
    show_status(view,'recheck')
    # Keep the first cause and the stop proof even if the tool is closed during capture.
    atomic_json(ROOT/('view-trial-'+view.invocation+'.json'),
                dict(report,finished=time.time(),error=repr(fault)))
    gate=ScanGate(view.path,view.invocation)
    gate.pid,gate.phase,gate.floor=view.pid,1,fault.floor
    stopped=stop['finished_monotonic']
    gate.recapture_since=stopped
    anchor=np.degrees(stop['joint_rad'])
    last=stopped+.2
    skipped=False
    while time.monotonic()<stopped+2.:
        tick()
        require_base(base)
        n.guard.check()
        current=n.guard.adapter
        if (n.guard.source.session!=session or not n.guard.stopped()
                or current.get('feed_error') or current.get('stop_latched') is not True
                or current.get('stop_epoch')!=adapter['stop_epoch']
                or current.get('goal_id')!=adapter['goal_id']
                or not np.all(np.abs(np.asarray(n.feed['q_actual'])-anchor)<=.02)):
            raise RuntimeError('原停止锁、反馈或停稳状态变化')
        if time.monotonic()<=stopped+.2:
            continue
        gate.read()
        for frame in gate.frames:
            if frame['at']<=last:
                continue
            if frame['phase']!=1:
                raise RuntimeError('停稳后相机阶段变化')
            previous=last
            last=frame['at']
            if not skipped:
                skipped=True
                since=last
                continue
            data['samples'].append(depth_summary(frame))
            if not frame['coverage'] or not frame['clear']:
                since=last
            elif last-previous>.35:
                since=previous
        if data['samples']:
            try:
                data['nearest_mm']=gate.require_window(since,gate.floor)
            except RuntimeError:
                continue
            data['status']='recovered'
            print('[仅诊断] 深度已恢复。仍保持停止锁，本轮没有到位，不自动继续。',flush=True)
            return
    data['status']='insufficient'
    print('[仅诊断] 深度尚未稳定，原停止锁和记录保留。',flush=True)


def trial(n, base, cycle, view, report, *, integrated=False):
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from dobot_msgs_v4.srv import GetPose, GetErrorID
    from std_srvs.srv import Trigger
    from view_path import SCAN_STOPS, plan_scan, NAMES as JOINTS
    from view_gate import ViewProgress
    from charge_startup_checks import parse_getpose
    from gun_pose_validation import require, tcp_from_link6, link6_from_controller

    observation_timeout = OBSERVATION_TIMEOUT_S if integrated else 10.

    def tick(seconds=.02):
        rclpy.spin_once(n,timeout_sec=seconds)

    error_client = n.create_client(GetErrorID, '/dobot_bringup_ros2/srv/GetErrorID')
    pose_client = n.create_client(GetPose, '/dobot_bringup_ros2/srv/GetPose')
    latch = n.create_client(Trigger,'/charge_robot/trajectory_adapter_stop')
    report.update(stops=[],legs=[])
    show_status(view,'home')
    print('[固定扫描] 先在原位看 ICP，稳定锁定就不换位。',flush=True)
    startup=time.monotonic()
    while view.last is None:
        tick(.03)
        require_base(base,planning=integrated)
        if time.monotonic()-startup>18.:
            raise RuntimeError('未收到本轮相机数据，保持原位')
        if FEED.exists() and json.loads(FEED.read_text())['invocation']==view.invocation:
            view.read()
    report['first_frame_s']=time.monotonic()-startup
    def look():
        tick()
        require_base(base,planning=integrated)
        view.read()

    prior=report.get('home_recheck')

    def record_lock(row,result):
        row['stats']=result['stats']
        # Keep exactly the real measurements used for the decision, excluding gaps.
        group=result['group']
        chosen=next(r for r in group if r['at']==row['stats']['selected_measurement_time'])
        if prior and view.phase==0 and not matches_camera_lock(matrix(prior['anchor']),chosen['full']):
            raise RuntimeError('原位复核时充电口位姿已变化，不继续')
        report['lock_samples']=[dict(at=r['at'],matrix=r['full']) for r in group]
        if chosen.get('mouth'):
            report['lock_mouth']=chosen['mouth']
        report.update(outcome='locked',lock_phase=view.phase,lock_at=group[-1]['at'],camera_pid=view.pid,
                      lock_by_frames=result.get('lock_by_frames',False))
        show_status(view,'locked')
        if report['lock_by_frames']:
            print(f"[锁定] 观察位 {len(group)} 帧实测一致，跳过 {row['stats']['depth_gaps']} 帧短暂缺测。",flush=True)
        else:
            print('[锁定] '+row['position']+' ICP 已连续锁定，结束扫描。',flush=True)

    def check_lock(poll, since, label, direction=None):
        # Only count observations acquired here, after the robot settled.
        home=view.phase==0
        deadline=since+(4. if home else observation_timeout)
        refresh=since+4.
        baseline=0 if home else view.processed
        notified=False
        row=dict(position=label, phase=view.phase, since=float(since))
        report['stops'].append(row)
        latest=-1.
        seen=False
        enough=False
        while time.monotonic()<deadline:
            poll()
            now=time.monotonic()
            if not home and view.coverage_gaps and not notified:
                print('[停稳重采] 覆盖不足的帧不计数。原地等新的七帧，原时限不变。',flush=True)
                notified=True
            if now>=deadline:
                break
            # The panel expires the display-only recheck label after five seconds.
            if not home and now>=refresh:
                show_status(view,'recheck',direction)
                refresh=now+4.
            samples=[f for f in view.results if f['phase']==view.phase and f['at']>since]
            if not samples or samples[-1]['at']==latest:
                continue
            latest=at=samples[-1]['at']
            seen=seen or any(view.measured(f) for f in samples)
            result=view.locked(since,by_frames=integrated and not home)
            row.update(elapsed_s=round(at-since,3),seen=seen,measurements=view.processed-baseline)
            if result:
                record_lock(row,result)
                return True
            enough=len(samples)>=6 and at-samples[0]['at']>=.7
            if home and at-since>=1.5 and enough and now-at<=.4:
                return False
        if not home and view.coverage_gaps and not enough:
            raise RuntimeError('观察位覆盖不足后未收到足够的新鲜 ICP 测量，未进入预对准')
        if not home and enough and time.monotonic()-latest<=.4:
            return False
        raise RuntimeError('停点未取得足够的新鲜 ICP 结果，不继续移动')

    def require_idle():
        if n.guard.adapter and n.guard.adapter.get('stop_latched'):
            raise RuntimeError('扫描保护锁仍在。请先确认停稳、负载和路径安全，按 home 回位后取消使能。若已在 home 且未使能，点 home 复核解锁')
        n.guard.idle()

    initial=np.nextafter(view.last['at'],-np.inf)
    locked=check_lock(look,initial,'原位')
    if prior and (not n.feed or max(abs(np.asarray(n.feed['q_actual'])-prior['settled_deg']))>.1):
        raise RuntimeError('原位锁定后机械臂起点发生变化，不继续')
    if locked:
        return
    # The shortest permitted preset sets the first depth check. Freeze the
    # selected budget before planning, and recheck it before sending.
    minimum = view.PLANNED_END_MM + view.RESERVE_MM + 50
    if not n.feed or n.feed.get('EnableStatus')!=1:
        print('[只观察] 未确认使能，本轮未锁定，不规划或执行扫描。',flush=True)
        try:
            report['nearest_start_mm']=view.require_window(initial,minimum)
        except RuntimeError as error:
            print('[测距] '+str(error),flush=True)
        else:
            print('[测距] 最近 %.0f mm，画面深度检查通过，镜头下方净空仍须现场核实。'%report['nearest_start_mm'],flush=True)
        return
    require_idle()
    try:
        report['nearest_start_mm']=view.require_window(initial,minimum)
    except CoverageShortfall:
        if not integrated:
            raise
        # Before planning only. Keep the original Home deadline and nearest return.
        print('[原位重采] 深度覆盖不足，等待新的完整测距和方向。',flush=True)
        deadline=initial+4.
        nearest=float('inf')
        checked=initial
        count=0
        while True:
            for row in view.frames:
                if row['at']<=checked:
                    continue
                checked=row['at']
                try:
                    view.require_depth(row,minimum)
                except CoverageShortfall:
                    initial=checked
                    count=0
                    report['home_coverage_gap']=depth_summary(row)
                else:
                    count+=1
                nearest=min(nearest,row.get('min_return_mm',row['nearest_mm']))
            if time.monotonic()>=deadline:
                raise RuntimeError('原位深度覆盖未恢复，未发动作')
            if count>=6 and checked-initial>=.7:
                fresh=[f for f in view.frames if f['at']>initial]
                if fresh[-1]['at']-fresh[0]['at']>=.7:
                    report['nearest_start_mm']=min(nearest,view.require_window(initial,minimum))
                    break
            look()
            require_idle()
    view.floor=minimum
    session=n.guard.source.session
    epoch=n.guard.adapter['stop_epoch']
    home=np.asarray(n.feed['q_actual'],float).copy()
    limits=18

    class FoundAtRest(Exception):
        pass

    # Diagnostic peaks only. Reuse the existing feedback clock and write
    # them once with the trial report, never poll devices for diagnostics.
    previous_poll=last_lock_frame=None
    def monitor():
        nonlocal previous_poll,last_lock_frame
        if view.progress is not None:
            now=time.monotonic()
            peak=report['motion_peak_ms']
            peak['adapter_age']=max(peak['adapter_age'],(now-n.guard.adapter_stamp)*1000)
            peak['joint_age']=max(peak['joint_age'],(now-n.guard.source.rx_ns/1e9)*1000)
            if previous_poll is not None:
                peak['poll_gap']=max(peak['poll_gap'],(now-previous_poll)*1000)
            previous_poll=now
        require_base(base,planning=integrated and not report['legs'])
        n.guard.check()
        a=n.guard.adapter
        if (n.guard.source.session!=session or n.feed.get('EnableStatus')!=1 or
                a['stop_latched'] or a['stop_epoch']!=epoch or a.get('feed_error') or
                not latch.service_is_ready() or not n.robot_clients['Stop'].service_is_ready()):
            raise RuntimeError('使能、反馈会话或停止通道已变化')
        q=np.asarray(n.feed['q_actual'],float)
        if np.any(abs(q-home)>limits) or abs(q[2])>=156 or abs(q[2])>abs(home[2])+.1:
            raise RuntimeError('关节反馈超出固定扫描范围')
        if view.progress is not None:
            view.progress.update(n.guard.source.rx_ns/1e9,q)
        view.read()
        # An isolated hit no longer prevents observation. A true home lock wins
        # until we finish selecting the view and switch to depth-only mode.
        if view.phase==0 and view.results and view.results[-1]['at']!=last_lock_frame:
            last_lock_frame=view.results[-1]['at']
            result=view.locked(initial)
            if result:
                raise FoundAtRest(result)

    n.watch=monitor
    n.monitoring=True

    def idle():
        tick()
        monitor()
        require_idle()

    def wait_hint(key,after):
        # Wait at rest for new measurements. Never extend the age of an old hint.
        start=time.monotonic()
        deadline=start+(3. if integrated else 1.2)
        while True:
            try:
                if integrated:
                    plan = dict(planned_hint=report['hint'],planned_at=after) if key=='hint_check' else {}
                    hint=view.test_hint(initial,**plan)
                else:
                    hint=view.home_hint(initial)
                if hint['at']<=after:
                    raise view.HintPending('等待规划后的新口沿测量')
            except view.HintPending as error:
                if time.monotonic()>=deadline:
                    raise RuntimeError(f'{error}，未确认方向，保持原位') from error
                if key+'_wait' not in report:
                    report[key+'_wait']=str(error)
                    print('[原位观察] '+str(error)+'，继续检查 ICP 和取景方向。',flush=True)
                last=view.results[-1]['at'] if view.results else None
                idle()
                while (view.results and view.results[-1]['at']==last and time.monotonic()<deadline):
                    idle()
                continue
            hint['wait_s']=round(time.monotonic()-start,3)
            report[key]=hint
            return hint

    def read_robot(target):
        n.mode()
        alarm=n.call(error_client,GetErrorID.Request())
        if alarm.res!=0 or alarm.robot_return.replace(' ','').strip()!='{[]}':
            raise RuntimeError('报警信息异常')
        q=n.current()
        actual=link6_from_controller(parse_getpose(n.call(pose_client,GetPose.Request(user=0,tool=0))))
        model=n.pose(q,JOINTS,raw=True)
        idle()
        if (n.guard.source.session != session or not np.isfinite(q).all() or
                np.max(abs(np.degrees(q-target))) > .1 or
                np.max(abs(np.degrees(q)-n.feed['q_actual'])) > .1):
            raise RuntimeError('实际关节位置或反馈会话与本次观察不符')
        return require(tcp_from_link6(actual), tcp_from_link6(model))

    def move(leg, record):
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=JOINTS
        for point in leg['points']:
            p=JointTrajectoryPoint()
            p.positions=point['positions']
            p.time_from_start.sec=point['time_from_start']['sec']
            p.time_from_start.nanosec=point['time_from_start']['nanosec']
            goal.trajectory.points.append(p)
        finish=np.array(leg['points'][-1]['positions'])
        view.dz=leg['home_offset_mm'][2]
        report['motion_peak_ms']=dict(adapter_age=0.,joint_age=0.,poll_gap=0.)
        record['tracking']={}
        def submit():
            if view.last['phase']!=1 or view.phase!=1:
                raise RuntimeError('未确认相机已进入仅深度模式')
            view.progress=ViewProgress(leg,record['tracking'])
            view.progress.update(n.guard.source.rx_ns/1e9,n.feed['q_actual'])
            record['submitted']=time.monotonic()
        hits=view.hits
        dispatch(n,goal,monitor,leg['duration_s'],report,on_submit=submit)
        try:
            expected=bytes(n.active.goal_id.uuid).hex()
            steady=0
            previous=n.guard.source.token
            deadline=time.monotonic()+3.
            while steady<3 and time.monotonic()<deadline:
                tick()
                monitor()
                if previous==n.guard.source.token:
                    continue
                previous=n.guard.source.token
                a=n.guard.adapter
                ok=(a.get('goal_id')==expected and a['quiescent'] and not a['busy'] and
                    not a['streaming'] and a['inflight']==0 and n.feed['robot_mode']==5 and
                    max(abs(np.asarray(n.feed['qd_actual'])))<=.1 and
                    max(abs(np.degrees(finish)-n.feed['q_actual']))<=.1)
                steady=steady+1 if ok else 0
            if steady<3:
                raise RuntimeError('本段目标编号、到位或停稳反馈未确认')
            record['endpoint']=read_robot(finish)
            record.update(goal_id=expected,stopped=time.monotonic(),moving_hits=view.hits-hits)
        except BaseException as error:
            report['outcome']='endpoint_unconfirmed'
            abort_motion(n,report,error)
            raise
        n.active=None
        view.progress=None
        view.floor=view.END_MM
        report['outcome']='verified'

    try:
        hint=wait_hint('hint',initial)
        if prior and prior.get('mouth'):
            u,v=prior['mouth']
            if max(abs(hint['u']-u),abs(hint['v']-v))>16:
                raise RuntimeError('原位锁定后充电口位置变化，不靠近')
        nearest=view.require_window(initial,minimum)
        if 'home_coverage_gap' in report:
            nearest=min(nearest,report['nearest_start_mm'])
        report['nearest_start_mm']=nearest
        direction=hint['direction']
        offset=view.select_stop(SCAN_STOPS[direction], report['nearest_start_mm'], hint)
        report['required_start_mm']=view.floor=view.PLANNED_END_MM+view.RESERVE_MM+offset[2]
        contacts=bool(hint.get('contact_frames'))
        show_status(view,'ready',direction,offset,contacts=contacts)
        if contacts:
            print('[触点粗找口] 仅选观察方向，停稳后仍须完整 ICP 锁定。',flush=True)
        print('[单段观察] 原位未锁，偏离光心 %+.0f 像素，最近点 %.0f 毫米，选择%s、沿镜头前移 %d 毫米。'%
              (hint['offset_px'],report['nearest_start_mm'],DIRECTION[direction],offset[2]),flush=True)
        idle()
        if not n.action.server_is_ready():
            raise RuntimeError('轨迹适配器未就绪')
        planning=time.monotonic()
        leg=plan_scan(n,direction,offset)
        planned=time.monotonic()
        report['planning_s']=planned-planning
        report['plan']=[{k:v for k,v in leg.items() if k!='points'}]
        first=np.array(leg['points'][0]['positions'])
        home=np.degrees(first)
        report['start']=read_robot(first)
        x,_,z=leg['home_offset_mm']
        print('[纯规划] 一段%s，镜头横移 %+.0f、沿镜头前移 %.0f、基座竖直抬高约 %.1f 毫米。斜线总长 %.1f 毫米，预计 %.1f 秒。'%(
            DIRECTION[direction],x,z,leg['base_offset_mm'][2],leg['distance_mm'],leg['duration_s']),flush=True)
        if not integrated and not confirm(direction,z,idle):
            report['outcome']='cancelled'
            print('[取消] 未发动作。',flush=True)
            return
        idle()
        current=wait_hint('hint_check',planned)
        contacts=contacts or bool(current.get('contact_frames'))
        if current.get('route_held'):
            print('[取景复核] 目标位置相符，沿用已规划的%s路线。'%DIRECTION[direction],flush=True)
        elif contacts:
            print('[触点复核] 取景方向与规划一致，尚未锁定 ICP。',flush=True)
        if not integrated and (abs(current['u']-hint['u'])>16 or abs(current['v']-hint['v'])>16 or
                current['direction']!=direction and abs(abs(current['offset_px'])-55)>8):
            raise RuntimeError('规划期间充电口位置或方向变化，取消本轮观察')
        since=time.monotonic()
        view.request_phase(1)
        while True:
            idle()
            frames=[r for r in view.frames if r['phase']==1 and r['at']>since]
            if (len(frames)>=6 and frames[-1]['at']-since>=.9
                    and frames[-1]['at']-frames[0]['at']>=.7):
                break
            if time.monotonic()-since>4:
                raise RuntimeError('相机未确认仅深度模式或新帧不足，不移动')
        proof=read_robot(first)
        if precheck()!=base or check_cycle(cycle)!=cycle:
            raise RuntimeError('底盘或观察会话变化')
        idle()
        if (time.monotonic()-since>5 or not n.action.server_is_ready() or
                max(abs(np.degrees(first)-n.feed['q_actual']))>.1):
            raise RuntimeError('复核过期、起点或适配器改变')
        nearest=view.require_window(since,view.floor)
        if integrated:
            # A single existing offset can only be checked, never changed.
            view.select_stop((offset,),nearest,current)
            require_entry(True)
            report['panel_approval_at']=consume_approval(base,contacts=contacts)
        record=dict(index=1,start=proof,nearest_mm=nearest,home_offset_mm=leg['home_offset_mm'],speed_cap_mm_s=11)
        limits=np.asarray(leg['joint_change_limit_deg'])
        report['legs'].append(record)
        print('[扫描] 最高 11 毫米/秒，移动中保持深度和近障检查，停稳再做 ICP。',flush=True)
        show_status(view,'moving',direction,offset,contacts=contacts)
        frame_start=view.count
        try:
            move(leg,record)
        except CoverageShortfall as fault:
            if integrated and report.get('stop'):
                try:
                    stopped_depth_report(n,base,session,view,report,fault,tick)
                except Exception as exc:
                    if 'recapture' in report:
                        report['recapture'].update(status='interrupted',detail=str(exc))
                    print('[仅诊断] 停稳重采已结束，保留原停止原因。',exc,flush=True)
            raise
        record['motion_depth_frames']=view.count-frame_start
        # The goal, endpoint and standstill were verified by move(). Never use
        # this waiting mode while the action is pending or during the handoff.
        if integrated:
            view.recapture_since=record['stopped']
        while time.monotonic()<record['stopped']+.2:
            idle()
        since=time.monotonic()
        view.request_phase(2)
        show_status(view,'recheck',direction)
        print(f'[停稳复核] 已到位，使用新画面重做 ICP，最多等 {observation_timeout:g} 秒，锁定即结束等待。',flush=True)
        if check_lock(idle,since,'观察位',direction):
            return
        report['outcome']='finished_without_lock'
        print('[扫描结束] 未锁定，不再移动。不重试、不插入、不自动回位。',flush=True)
    except FoundAtRest as found:
        row=report['stops'][0]
        row.update(seen=True,elapsed_s=round(view.results[-1]['at']-initial,3),measurements=view.processed)
        record_lock(row,found.args[0])
    finally:
        view.recapture_since=None
        if view.coverage_gaps:
            report['coverage_gaps']=view.coverage_gaps
            report['last_coverage_gap']=view.last_gap
        report.update(frame_count=view.count,icp_count=view.processed,full_count=view.hits,first_full_at=view.first_hit)


def ready_for_test(node,view,report,base,cycle):
    if report['outcome']!='locked':
        print('[test 停止] 没有取得稳定锁定。未进入预对准，不会回位或重试。',flush=True)
        return False
    require_entry(True)
    if precheck()!=base or check_cycle(cycle)!=cycle:
        raise RuntimeError('锁定后底盘或工作周期已变化')
    if node.guard.adapter and node.guard.adapter.get('stop_latched'):
        raise RuntimeError('上次保护停止仍锁定轨迹发送，未进入预对准。请核实停稳和负载，扫描锁需回位并取消使能后复核')
    node.guard.idle()
    view.floor=view.PLANNED_END_MM if view.phase==0 else view.END_MM
    view.read()
    view.require_depth(view.last,view.floor)
    if (node.feed.get('EnableStatus')!=1 or view.phase%2 or view.phase!=report['lock_phase']
            or view.last['phase']!=view.phase):
        raise RuntimeError('锁定、使能或相机阶段已变化，未进入预对准')
    report.update(ready_for_test=True, base_identity=base, settled_deg=list(node.feed['q_actual']))
    print('[test] 停点锁定，交接本轮测量，由预对准核对最新画面后规划。',flush=True)
    return True


def interrupt(sig, frame):
    raise KeyboardInterrupt


def record_depth_veto(view, report):
    if not view.depth_veto:
        return
    row, measured, floor, moving = view.depth_veto
    report['depth_veto'] = dict(pid=view.pid, at=row['at'], number=row['number'],
        phase=row['phase'], near_px=row['near_px'], nearest_mm=measured,
        required_mm=floor, end_mm=view.END_MM, moving=moving)
    if moving:
        report['depth_veto']['remaining_mm'] = floor-view.END_MM
        print(f'[近物说明] 本帧要求 {floor:.1f} mm = 停点底线 {view.END_MM:.1f} mm'
              f' + 剩余前移 {floor-view.END_MM:.1f} mm。',flush=True)


def main():
    base=precheck()
    recovery=len(sys.argv)==3 and sys.argv[1]=='--recover-home'
    integrated=recovery or sys.argv[1:] in (['--check-test'], ['--for-test'])
    require_entry(integrated)
    if sys.argv[1:] in (['--check'], ['--check-test']):
        return 0
    if not recovery and sys.argv[1:] not in (['--single'], ['--for-test']):
        raise RuntimeError('观察入口无效')
    old=recover_home(base,sys.argv[2]) if recovery else None
    cycle=check_cycle(old['cycle_id'] if old else None)
    invocation=os.environ['CHARGE_VIEW_INVOCATION']
    view=ScanGate(FEED,invocation)
    report=dict(invocation=invocation, cycle_id=cycle, procedure='stationary_scan_v2', outcome='not_sent',
                planned_end_mm=view.PLANNED_END_MM, observation_floor_mm=view.END_MM,
                physical_clearance_measured=False, started=time.time())
    if old:
        view.pid=old['camera_pid']
        stamp=old['stops'][0]['stats']['selected_measurement_time']
        anchor=next(r['matrix'] for r in old['lock_samples'] if r['at']==stamp)
        report['home_recheck']=dict(request=sys.argv[2],lock_at=old['lock_at'],mouth=old.get('lock_mouth'),
                                    settled_deg=old['settled_deg'],anchor=anchor)
        print('[原位复核] 重新看当前画面。方向、距离和路径都通过才使用本轮唯一一次观察。',flush=True)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from insertion_runtime import Runner
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    from insertion_safety import wait_future

    class ObservationRunner(Runner):
        watch=None

        def call(self,client,request):
            result=super().call(client,request)
            if client is self.fk and (list(result.fk_link_names)!=['Link6'] or
                    len(result.pose_stamped)!=1 or result.pose_stamped[0].header.frame_id.lstrip('/')!='base_link'):
                raise RuntimeError('观察 FK 返回的连杆或参考系与现场模型不符')
            return result

        def checked_wait(self,future,timeout):
            return wait_future(self,future,timeout,self.watch)

    node=ObservationRunner()
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,interrupt)
    try:
        trial(node,base,cycle,view,report,integrated=integrated)
        if integrated and not ready_for_test(node,view,report,base,cycle):
            return 2
        return 0
    except BaseException as error:
        report['error']=repr(error)
        if hasattr(error,'evidence'):
            report['stop']=error.evidence
        print('[观察终止]',str(error) or '操作中断','请现场核实停稳，不自动重试。',flush=True)
        return 2
    finally:
        if report.get('ready_for_test') and not report.get('error'):
            show_status(view,'handoff')
        elif report['outcome']!='locked' or report.get('error'):
            show_status(view,'unlocked')
        report.update(frame_count=view.count,icp_count=view.processed,full_count=view.hits,first_full_at=view.first_hit)
        report['nearest_by_phase']=view.nearest
        record_depth_veto(view, report)
        report['finished']=time.time()
        atomic_json(ROOT/('view-trial-'+invocation+'.json'),report)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        print('[观察拒绝]',exc,flush=True)
        sys.exit(2)
