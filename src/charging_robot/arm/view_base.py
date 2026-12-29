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
        self.proof = None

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


def _witness(snapshot):
    """Independent controller observation, never an authorization on its own."""
    a, raw = snapshot['arbiter'], snapshot['raw_odom']
    w = a.get('parking_witness')
    if (isinstance(w, dict) and finite(w.get('since')) and 0 < w['since'] <= a['output_monotonic_s']
            and finite(w.get('source_stamp')) and type(w.get('relay_sequence')) is int
            and type(raw.get('relay_sequence')) is int and type(raw.get('relay_still_from')) is int
            and raw.get('pose') and not any(raw['velocity'])):
        return w


class ExpiredFeedback(RuntimeError):
    """Aging evidence cannot authorize motion, even while a planner waits."""
    def __init__(self, message, oldest, identity, witnessed=False):
        super().__init__(message)
        # Time to collect NEW samples while no command has been submitted.
        # The 250 ms maximum age for using a sample never changes.
        self.deadline = oldest + (1. if witnessed else .5)
        self.identity = identity


def _pending_motion(path, identity, deadline):
    """Identify an unsubmitted step. This never grants a motion or renews a timestamp."""
    from charging_robot.arm.arm_approval import RUNS
    try:
        token = identity['invocation']
        state = json.loads(path.with_suffix('.json').read_text())
        if (state['invocation'] != token or state['action'] != 'test' or state['phase'] != 'running'
                or state.get('scan_test') is not True or state.get('observe') is not True):
            return None
        reserved = False
        try:
            ticket = json.loads(path.with_suffix('.test-step').read_text())
        except FileNotFoundError:
            # The executor has reserved this ticket and cannot use it a second time.
            ticket = json.loads(path.with_suffix('.test-preflight').read_text())
            reserved = True
        stage, approved = ticket['stage'], ticket['approved_at']
        if (ticket['kind'] != 'panel_test' or ticket['identity'] != identity or
                stage not in ('camera', 'gun') or not finite(approved)):
            return None
        report = RUNS/('view-trial-'+token+'.json')
        trial = json.loads(report.read_text()) if report.exists() else None
        if stage == 'camera' and (trial is None or trial['lock_phase'] == 0):
            # While moving the scanner has spent .scan-once, even if an earlier
            # Home report still exists. Only a new, settled phase 2 can follow.
            scan = json.loads(path.with_suffix('.scan-once').read_text())
            if (scan['kind'] != 'single_observation_130_150' or scan['identity'] != identity
                    or scan['approved_at'] != approved):
                return None
            if trial is None:
                now = time.monotonic()
                return ('scan', approved) if not reserved and 0 <= now-approved <= 45 and now < deadline else None
        cycle = json.loads((RUNS/'workflow_cycle.json').read_text())
        if (trial['invocation'] != token or trial['outcome'] != 'locked' or trial.get('error')
                or trial['ready_for_test'] is not True or trial['lock_phase'] not in (0,2)
                or trial['base_identity'] != identity or cycle['status'] != 'started'
                or not cycle['cycle_id'] or trial['cycle_id'] != cycle['cycle_id']):
            return None
        if stage == 'gun':
            selection = json.loads((RUNS/'latest_camera_pose_selection.json').read_text())
            feedback = json.loads((RUNS/'latest_camera_execution_feedback.json').read_text())
            if (ticket['cycle_id'] != cycle['cycle_id'] or selection['cycle_id'] != cycle['cycle_id']
                    or selection['stage'] != 'camera' or selection['status'] != 'accepted'
                    or not ticket['previous'] or ticket['previous'] != selection['camera_plan_id']
                    or feedback['plan_id'] != ticket['previous'] or feedback['stage'] != 'camera'
                    or feedback['status'] != 'verified' or feedback['passed'] is not True):
                return None
        now = time.monotonic()
        if 0 <= now-approved <= 120 and now < deadline:
            return stage, approved, cycle['cycle_id'], ticket.get('previous')
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return None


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
            raise ExpiredFeedback(f'{message}，最久为{labels[ages.index(oldest)]} {(elapsed+oldest)*1000:.1f} 毫秒',
                                  taken-oldest, identity, _witness(s))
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
        if 'parking_witness' in s['arbiter']:
            snapshot['arbiter']['parking_witness'] = s['arbiter']['parking_witness']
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
        self.last_recovery = None
        self.waiting = self.wait_deadline = self.catchup_target = None

    def start(self):
        self._refresh()
        Thread(target=self._run, name='view-parking', daemon=True).start()

    def _pending(self, expired):
        if self.failure or self.closed.is_set() or expired.identity != self.identity:
            return False
        deadline = expired.deadline
        if self.wait_deadline is not None:
            deadline = min(deadline, self.wait_deadline)
        pending = _pending_motion(self.path, self.identity, deadline)
        if not pending or (self.waiting and pending != self.waiting):
            return False
        self.waiting = pending
        self.wait_deadline = deadline
        return True

    def can_drain(self):
        """Called only for delayed samples. Never wait or publish in a ROS callback."""
        last = self.last
        if self.failure or self.closed.is_set() or not last or not _witness(last):
            return False
        try:
            evidence(last, self.identity['invocation'])
        except ExpiredFeedback as expired:
            return self._pending(expired)
        return False

    def _catching_up(self, s):
        # Stale callbacks may be draining in any order. No stale data is written
        # to disk. Actual errors and a broken independent stop interval are final.
        old = self.last and _witness(self.last)
        if old and s['raw_odom'] is not None:
            self._same_stop(s)
        elif s['raw_odom_error'] != '原始里程反馈过期':
            return False
        current = s['arbiter'].get('parking_witness')
        if not old or not isinstance(current, dict) or current.get('since') != old['since']:
            return False
        a = s['arbiter']
        return (s['raw_odom_error'] in (None,'原始里程反馈过期') and s['odom_frame_valid']
                and min(s['arbiter_age'],s['odom_age'],s['ros_now']-s['raw_odom_timing']['source_stamp']) >= 0
                and not any(s['velocity']) and s['docking_hold'] and not s['software_stop']
                and not s['busy'] and not s['navigation_busy'] and not s['return_active']
                and not s['manual'] and not s['motion_recovery_required']
                and not s['manual_stop_pending'] and not s['stop_reset_pending']
                and s['stationary_since'] == self.identity['stationary_since']
                and s['raw_stationary_since'] == self.identity['raw_since']
                and a['owner'] == s['control_owner'] == self.identity['owner']
                and a['instance_id'] == self.identity['instance'] and a['raw_epoch'] == self.identity['arbiter_epoch']
                and a['raw_source_key'] == self.identity['source'] and not a['driver_reset_pending']
                and a['graph_ready'] and a['commissioned'] and a['driver_watchdog_ready'] and a['driver_gate_verified']
                and a['mode'] == 'stop' and not a['fault'] and a['raw_odom_ready']
                and a['output_v_m_s'] == a['output_w_rad_s'] == 0. and self.can_drain())

    def _same_stop(self, s):
        old, new = _witness(self.last), _witness(s)
        previous, raw = self.last['raw_odom'], s['raw_odom']
        if (not old or not new or new['since'] != old['since'] or previous['pose'] != raw['pose']
                or previous['relay_still_from'] != raw['relay_still_from'] or any(s['velocity'])
                or _identity(s, self.identity['invocation']) != self.identity):
            raise RuntimeError('等待新反馈期间，独立停车记录中断或位置改变')
        return old, new

    def _caught_up(self, s):
        old, new = self._same_stop(s)
        previous, raw = self.last['raw_odom'], s['raw_odom']
        # Pin the first fresh pair. Do not chase a moving latest sequence
        # number when readers catch up in different callback orders.
        if self.catchup_target is None:
            self.catchup_target = (max(new['relay_sequence'], raw['relay_sequence']),
                                   max(new['source_stamp'], raw['source_stamp']))
        seq, stamp = self.catchup_target
        return (min(new['relay_sequence'], raw['relay_sequence']) >= seq
                and min(new['relay_sequence'], raw['relay_sequence']) > max(old['relay_sequence'], previous['relay_sequence'])
                and min(new['source_stamp'], raw['source_stamp'], s['odom_source_stamp']) + 1e-6 >= stamp
                and min(s['odom_received_at'], raw['received_at'], s['arbiter']['output_monotonic_s'])
                    > self.last['raw_odom_timing']['checked_at'])

    def _refresh(self):
        sample = self.snapshot()  # Bridge owns the snapshot lock. No Qt calls.
        expired = None
        try:
            packet = evidence(sample, self.identity['invocation'])
        except RuntimeError as exc:
            if self._catching_up(sample):
                return
            if not isinstance(exc, ExpiredFeedback):
                raise
            # The bridge itself was delayed. Never publish this snapshot.
            if self.last is None or not self._pending(exc):
                raise
            expired = exc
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
                    if expired is None or exc.deadline < expired.deadline:
                        expired = exc
                if expired is not None:
                    since = sample.get('parking_continuous_since')
                    if not self._pending(expired):
                        raise expired
                    if _witness(self.last):
                        if not self._caught_up(sample):
                            return
                    elif not finite(since) or not 0 < since <= self.last['raw_odom_timing']['checked_at']:
                        raise expired
                    recovery = dict(stage=self.waiting[0],independent=bool(_witness(self.last)),
                        gap_ms=round(1000*(sample['raw_odom_timing']['checked_at']-self.last['raw_odom_timing']['checked_at']),1),
                        previous_sequence=self.last['raw_odom'].get('relay_sequence'),
                        current_sequence=sample['raw_odom'].get('relay_sequence'))
                    # Ticket checks can consume the last few ms of freshness.
                    # Drop only this replacement, keeping the original deadline.
                    if not self._pending(expired):
                        raise expired
                    try:
                        checked = evidence(packet['snapshot'], self.identity['invocation'])
                    except ExpiredFeedback as late:
                        if late.identity != self.identity or not self._pending(expired):
                            raise
                        return
                    if checked['identity'] != self.identity or time.monotonic() >= self.wait_deadline:
                        raise expired
            write_json(self.path, packet)
            if expired is not None:
                self.last_recovery = recovery
                self.recovered += 1
            self.last = packet['snapshot']
            self.waiting = self.wait_deadline = self.catchup_target = None

    def _run(self):
        try:
            delay = .04
            while not self.closed.wait(delay):
                started = time.monotonic()
                self._refresh()
                # Start-to-start cadence, without replaying missed cycles.
                delay = max(.005, .04 - (time.monotonic()-started))
        except Exception as exc:
            self.failure = self.failure or str(exc)
            self.close()

    def check(self, *, planning=False):
        if self.failure or self.closed.is_set():
            raise RuntimeError(self.failure or '停车确认已结束')
        try:
            evidence(self.last, self.identity['invocation'])
        except ExpiredFeedback as exc:
            if planning and self._pending(exc):
                return False
            raise
        return True

    def close(self):
        self.closed.set()
        with self.lock:
            self.path.unlink(missing_ok=True)
            self.path.with_suffix('.test-preflight').unlink(missing_ok=True)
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
        try:
            identity = evidence(packet['snapshot'], invocation)['identity']
        except ExpiredFeedback as exc:
            if exc.identity != packet['identity']:
                raise RuntimeError('底盘停稳区间、来源或观察会话已改变') from exc
            raise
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
            # Even the first precheck must pin the replacement to the verified old snapshot.
            expected = exc.identity
            pending = planning and _pending_motion(path, expected, exc.deadline)
            if not pending:
                raise
            print('[动作未下发] 原地等待新反馈，核对本轮连续停车记录。', flush=True)
            while (remaining := exc.deadline-time.monotonic()) > 0:
                time.sleep(min(.02, remaining))
                try:
                    identity = read_proof(path, invocation, expected)
                except ExpiredFeedback:
                    if _pending_motion(path, expected, exc.deadline) != pending:
                        break
                    continue
                if _pending_motion(path, expected, exc.deadline) == pending:
                    return identity
                break
            raise
    except (OSError, KeyError, TypeError, ValueError) as exc:
        raise RuntimeError('缺少本轮观察终端记录') from exc
