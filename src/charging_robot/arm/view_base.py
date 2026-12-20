"""Read-only panel evidence for a single observation. No ROS or motion commands."""
import json
import os
from pathlib import Path
import time
from threading import Event, Lock, Thread

from charging_robot.arm.arm_tools_guard import base_tool_reason, finite, locked_base_ready
from charging_robot.shared.json_file import write_json


class ParkingContinuity:
    """Track actual callback gaps under the bridge lock, without an extra timer."""
    def __init__(self):
        self.until = {}
        self.since = 0.

    def note(self, lane, received, source_age, valid):
        # Validity of the *prior source* must extend to reception of the next.
        if not valid or not finite(source_age) or not 0 <= source_age <= .25:
            self.until.pop(lane, None)
            self.since = received
            return
        if received > self.until.get(lane, 0.):
            self.since = received
        self.until[lane] = received + (.25 - source_age)

    def arbiter(self, a, owner, received):
        stamp = a.get('output_monotonic_s')
        self.note('arbiter', received, received-stamp if finite(stamp) else None,
                  a.get('owner') == owner and a.get('mode') == 'stop' and a.get('fault') is None
                  and a.get('output_v_m_s') == a.get('output_w_rad_s') == 0.
                  and a.get('driver_reset_pending') is False and all(a.get(k) is True for k in
                      ('graph_ready','commissioned','driver_gate_verified','driver_watchdog_ready','raw_odom_ready')))

    def continuous_since(self, now):
        if len(self.until) == 3 and now <= min(self.until.values()):
            return self.since


class ExpiredFeedback(RuntimeError):
    """Aging evidence cannot authorize motion, even while a planner waits."""
    def __init__(self, message, oldest):
        super().__init__(message)
        self.deadline = oldest + .5


def _waiting_for_camera(path, identity, deadline):
    # The camera ticket already exists while scanning. Require the completed
    # observation as well. The executor consumes the ticket before any motion.
    from charging_robot.arm.arm_approval import RUNS
    try:
        token = identity['invocation']
        state = json.loads(path.with_suffix('.json').read_text())
        if (state['invocation'] != token or state['action'] != 'test' or state['phase'] != 'running'
                or state.get('scan_test') is not True or state.get('observe') is not True):
            return False
        trial = json.loads((RUNS/('view-trial-'+token+'.json')).read_text())
        cycle = json.loads((RUNS/'workflow_cycle.json').read_text())
        ticket = json.loads(path.with_suffix('.test-step').read_text())
        now = time.monotonic()
        return (trial['invocation'] == token and trial['outcome'] == 'locked' and not trial.get('error')
                and trial['ready_for_test'] is True and trial['lock_phase'] in (0,2)
                and trial['base_identity'] == identity == ticket['identity']
                and cycle['status'] == 'started' and trial['cycle_id'] == cycle['cycle_id']
                and ticket['kind'] == 'panel_test' and ticket['stage'] == 'camera'
                and 0 <= now-ticket['approved_at'] <= 120 and now < deadline)
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return False


def proof_path(state):
    return Path(state).resolve().with_suffix('.view-base')


def _identity(s, invocation):
    a, raw = s['arbiter'], s['raw_odom']
    ids = dict(invocation=invocation, owner=s['control_owner'], instance=a['instance_id'],
               source=raw['source_key'], panel_epoch=raw['raw_epoch'], arbiter_epoch=a['raw_epoch'])
    if (not all(isinstance(v, str) and v for v in ids.values()) or
            a['owner'] != ids['owner'] or a['raw_source_key'] != ids['source']):
        raise RuntimeError('底盘控制权或里程来源未确认')
    return dict(**ids, stationary_since=s['stationary_since'], raw_since=s['raw_stationary_since'])


def _unready_reason(s, arbiter, elapsed):
    """Describe only the failed snapshot. The arbiter doesn't report its own raw odometry age."""
    def ms(now, stamp=0.):
        return f'{(now-stamp)*1000:.1f}' if finite(now) and finite(stamp) else '缺失'

    issues = []
    if not s['raw_odom'] or s['raw_odom_error'] is not None:
        t = s['raw_odom_timing']  # Last timestamps survive even when the tracker refuses the sample.
        issues.append(f"面板原始里程({s['raw_odom_error'] or '无数据'}) 接收 {ms(t['checked_at'],t.get('received_at'))}，"
                      f"源 {ms(s['ros_now'],t.get('source_stamp'))} 毫秒")
    if s['odom_frame_valid'] is not True:
        issues.append(f"里程计坐标系或时间戳异常，年龄 {ms(s['odom_age'])} 毫秒")
    if arbiter['fault'] is not None:
        issues.append(f"仲裁故障 {arbiter['fault']}")
    if arbiter['raw_odom_ready'] is not True:
        issues.append('仲裁原始里程' + str(arbiter.get('raw_odom_error') or '未就绪'))
    for fields, expected, labels in (
        (s, False, dict(motion_recovery_required='待恢复', software_stop='软件停车', return_active='返程',
                        navigation_busy='导航', busy='底盘忙', manual='手动控制',
                        manual_stop_pending='手动停车待确认', stop_reset_pending='复位待确认')),
        (arbiter, True, dict(commissioned='仲裁未启用', driver_watchdog_ready='驱动看门狗未就绪')),
        (arbiter, False, dict(driver_reset_pending='驱动复位待确认'))):
        issues.extend(label for key,label in labels.items() if fields[key] is not expected)
    return ('底盘连接、控制或里程反馈未就绪：' + '，'.join(issues) +
            f"；仲裁状态年龄 {ms(s['arbiter_age'])}，快照年龄 {ms(elapsed)} 毫秒")


def _check(s, invocation, *, held, live_arbiter):
    now = time.monotonic()
    taken = s['raw_odom_timing']['checked_at']
    if not finite(taken) or not 0 <= now-taken:
        raise RuntimeError('底盘停车凭证已过期')
    elapsed = now-taken
    a, raw = s['arbiter'], s['raw_odom']
    if (not raw or s['raw_odom_error'] is not None or a['fault'] is not None or
            s['motion_recovery_required'] is not False or s['software_stop'] is not False or
            s['return_active'] is not False or s['navigation_busy'] is not False or
            s['busy'] is not False or s['manual'] is not False or
            s['manual_stop_pending'] is not False or s['stop_reset_pending'] is not False or
            s['odom_frame_valid'] is not True or a['commissioned'] is not True or
            a['driver_watchdog_ready'] is not True or a['driver_reset_pending'] is not False or
            a['raw_odom_ready'] is not True):
        raise RuntimeError(_unready_reason(s, live_arbiter, elapsed))
    identity = _identity(s, invocation)
    for stamp in (identity['stationary_since'],identity['raw_since']):
        if not finite(stamp) or not 0 < stamp <= taken-2:
            raise RuntimeError('底盘尚未连续停稳两秒')
    if any(not finite(t) or t <= 0 for t in
           (raw['source_stamp'],raw['received_at'],s['ros_now'],a['output_monotonic_s'])):
        raise RuntimeError('底盘反馈时间缺失')
    if len(raw['velocity']) != 3:
        raise RuntimeError('原始里程速度缺失')
    if not held:
        # Preview has no hold yet. Check raw data here, then require the real lock below on launch.
        if (not finite(s['raw_stationary_s']) or s['raw_stationary_s'] < 2 or
                type(s['raw_stationary_samples']) is not int or s['raw_stationary_samples'] < 3 or
                any(not finite(v) or abs(v)>limit for v,limit in zip(raw['velocity'],(.01,.01,.02)))):
            raise RuntimeError('等待原始里程连续停稳两秒')
    ages = (s['arbiter_age'], s['odom_age'], taken-a['output_monotonic_s'],
            taken-raw['received_at'], s['ros_now']-raw['source_stamp'])
    if any(not finite(age) or not 0 <= age <= .25-elapsed for age in ages):
        labels = ('仲裁接收', '里程计', '仲裁输出', '原始里程接收', '原始里程源')
        details = '，'.join(f'{label} {age*1000:.1f}' if finite(age) else f'{label} 无效'
                           for label, age in zip(labels, ages))
        message = f'底盘反馈过期或时间异常（毫秒，限 250）{details}，快照年龄 {elapsed*1000:.1f}'
        if (all(finite(age) and 0 <= age <= .25 for age in ages)
                and held and not base_tool_reason(s, held=True) and locked_base_ready(s, taken)):
            oldest = max(ages)
            raise ExpiredFeedback(f'{message}，最久为{labels[ages.index(oldest)]} {(elapsed+oldest)*1000:.1f} 毫秒', taken-oldest)
        raise RuntimeError(message)
    reason = base_tool_reason(s, held=held)
    if reason:
        raise RuntimeError(reason)
    if held and not locked_base_ready(s, now):
        raise RuntimeError('未确认底盘占用、原始里程停稳或零速')
    return identity


def evidence(s, invocation, *, held=True):
    # Only serialize fields consumed by the stop guards. The map and scans stay in the panel.
    try:
        keys = ('control_owner','software_stop','docking_hold','busy','navigation_busy','manual',
                'return_active','manual_stop_pending','stop_reset_pending','motion_recovery_required',
                'stationary_s','stationary_samples','stationary_since','velocity','odom_age',
                'odom_frame_valid','arbiter_age','raw_stationary_s','raw_stationary_samples',
                'raw_stationary_since','raw_odom','raw_odom_error','raw_odom_timing','ros_now')
        fields = ('owner','instance_id','raw_epoch','raw_source_key','mode','fault','commissioned',
                  'graph_ready','driver_gate_verified','driver_watchdog_ready','driver_reset_pending',
                  'raw_odom_ready','output_v_m_s','output_w_rad_s','output_monotonic_s')
        snapshot = {k:s[k] for k in keys}
        # Only live bridge snapshots have the two odometry stamps. Align their
        # ages to capture time before _check adds elapsed time on every read.
        if 'odom_received_at' in s and 0 <= s['odom_age'] <= .25:
            snapshot['odom_age'] = max(s['raw_odom_timing']['checked_at'] - s['odom_received_at'],
                                       s['ros_now'] - s['odom_source_stamp'])
        snapshot['arbiter'] = {k:s['arbiter'][k] for k in fields}
        return dict(identity=_check(snapshot, invocation, held=held, live_arbiter=s['arbiter']), snapshot=snapshot)
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as exc:
        raise RuntimeError('底盘停稳凭证缺失或无效') from exc


class ParkingProof:
    """Keep sensor acquisition independent of terminal creation and Qt rendering."""
    def __init__(self, state, identity, snapshot):
        self.path = proof_path(state)
        self.identity = identity
        self.snapshot = snapshot
        self.closed = Event()
        self.lock = Lock()
        self.last = self.failure = None
        self.recovered = 0

    def start(self):
        self._refresh()
        Thread(target=self._run, name='view-parking', daemon=True).start()

    def _refresh(self):
        sample = self.snapshot()  # Bridge owns the snapshot lock. No Qt calls.
        try:
            packet = evidence(sample, self.identity['invocation'])
        except ExpiredFeedback as exc:
            # The bridge itself was delayed. Never publish this snapshot.
            if (self.last is None or not _waiting_for_camera(self.path, self.identity, exc.deadline)
                    or _identity(sample, self.identity['invocation']) != self.identity):
                raise
            sample = self.snapshot()
            packet = evidence(sample, self.identity['invocation'])
        if packet['identity'] != self.identity:
            raise RuntimeError('底盘停稳区间或控制权变化')
        with self.lock:
            if self.closed.is_set():
                return
            if self.last is not None:
                try:
                    self.check()
                except ExpiredFeedback as exc:
                    since = sample.get('parking_continuous_since')
                    if (not finite(since) or not 0 < since <= self.last['raw_odom_timing']['checked_at']
                            or not _waiting_for_camera(self.path, self.identity, exc.deadline)):
                        raise
                    # Only replace with independent fresh data. Neither the old
                    # packet nor its timestamp is ever renewed.
                    evidence(packet['snapshot'], self.identity['invocation'])
                    self.recovered += 1
            write_json(self.path, packet)
            self.last = packet['snapshot']

    def _run(self):
        try:
            delay = .04
            while not self.closed.wait(delay):
                started = time.monotonic()
                self._refresh()
                # Start-to-start cadence, without replaying missed cycles.
                delay = max(.005, .04 - (time.monotonic()-started))
        except Exception as exc:
            self.failure = str(exc)
            self.close()

    def check(self, *, planning=False):
        if self.failure or self.closed.is_set():
            raise RuntimeError(self.failure or '停车确认已结束')
        try:
            evidence(self.last, self.identity['invocation'])
        except ExpiredFeedback as exc:
            if planning and _waiting_for_camera(self.path, self.identity, exc.deadline):
                return False
            raise
        return True

    def close(self):
        self.closed.set()
        with self.lock:
            self.path.unlink(missing_ok=True)
            if self.failure:
                try:
                    write_json(self.path.with_suffix('.view-error'),
                               dict(invocation=self.identity['invocation'], reason=self.failure))
                except OSError:
                    pass


def read_proof(path, invocation, expected=None):
    try:
        if not path.is_absolute() or path.name != 'arm-tool-'+invocation+'.view-base':
            raise RuntimeError('观察凭证路径与本轮不符')
        packet = json.loads(path.read_text())
        if expected is not None and packet['identity'] != expected:
            raise RuntimeError('底盘停稳区间、来源或观察会话已改变')
        identity = evidence(packet['snapshot'], invocation)['identity']
        if identity != packet['identity']:
            raise RuntimeError('底盘停稳区间、来源或观察会话已改变')
        return identity
    except FileNotFoundError as exc:
        reason = '未获准继续观察'
        try:
            detail = json.loads(path.with_suffix('.view-error').read_text())
            if detail['invocation'] == invocation:
                reason = str(detail['reason'])
        except (OSError, ValueError, TypeError, KeyError):
            pass
        raise RuntimeError('面板已撤销停车凭证，'+reason) from exc
    except (OSError, KeyError, TypeError, ValueError) as exc:
        raise RuntimeError('停车凭证读取失败：'+str(exc)) from exc


def require_base(expected=None, *, planning=False):
    """Recheck the active invocation and input ages on every call, also during motion."""
    try:
        path = Path(os.environ['CHARGE_VIEW_BASE'])
        invocation = os.environ['CHARGE_VIEW_INVOCATION']
        state = json.loads(path.with_suffix('.json').read_text())
        if (state['invocation'] != invocation or state['action'] != 'test' or
                state['phase'] != 'running' or state['observe'] is not True):
            raise RuntimeError('当前观察终端已结束或会话不匹配')
        try:
            return read_proof(path, invocation, expected)
        except ExpiredFeedback as exc:
            if not planning or not _waiting_for_camera(path, expected, exc.deadline):
                raise
            print('[预对准未下发] 等待本轮新的停车反馈，最长总计 500 毫秒。', flush=True)
            while (remaining := exc.deadline-time.monotonic()) > 0:
                time.sleep(min(.02, remaining))
                if not _waiting_for_camera(path, expected, exc.deadline):
                    break
                try:
                    return read_proof(path, invocation, expected)
                except ExpiredFeedback:
                    continue
            raise
    except (OSError, KeyError, TypeError, ValueError) as exc:
        raise RuntimeError('缺少本轮观察终端记录') from exc
