"""One ordered panel test. Planning and endpoint acceptance stay in the executors."""
import json
import math
import os
from pathlib import Path
import signal
import time
import uuid

from view_scan import require_test_lock, lock_source


INTERRUPTS=(signal.SIGHUP,signal.SIGTERM,signal.SIGINT)


def init_executor():
    import rclpy
    if os.environ.get('CHARGE_SCAN_TEST')!='1':
        rclpy.init()
        return
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(sig,frame):
        raise KeyboardInterrupt('终端中断 '+signal.Signals(sig).name)
    for sig in INTERRUPTS:signal.signal(sig,interrupt)


class PanelStep:
    def __init__(self, root, plan):
        self.root, self.plan = root, plan
        self.scan = require_test_lock(root)
        # require_test_lock resolves the installed panel and verifies its current parking proof.
        from arm_approval import check_session
        self.state = Path(os.environ['CHARGE_VIEW_BASE']).with_suffix('.json')
        if check_session(self.state, 'test') != self.scan['invocation']:
            raise RuntimeError('面板与锁定记录不属于同一轮')
        self.identity = self.scan['base_identity']
        self.ticket = self.state.with_suffix('.test-step')
        self.grant = json.loads(self.ticket.read_text())
        self.stage = plan['stage']
        if (self.stage not in ('camera','gun','insertion') or not plan['plan_id'] or
                self.grant.get('kind') != 'panel_test' or self.grant.get('identity') != self.identity or
                self.grant.get('stage') != self.stage):
            raise RuntimeError('本轮面板确认不适用于当前阶段')
        self.confirmed_at = None
        self.attempted = False
        self.verify()
        if self.stage == 'insertion':
            self.ticket.unlink()
        else:
            # Reserve once, even on cancellation. Only an unsubmitted preflight
            # may wait for fresh parking evidence. Never restore a spent ticket.
            self.preflight = self.state.with_suffix('.test-preflight')
            self.ticket.rename(self.preflight)

    def check_expiry(self):
        if self.confirmed_at is None:
            grant_age=time.monotonic()-self.grant['approved_at']
            plan_age=time.time()-self.plan['planned_at']
            if not 0 <= grant_age <= 120 or not 0 <= plan_age <= 15:
                raise RuntimeError('本轮面板确认或轨迹已过期，请核实后重新规划')
            return min(120-grant_age,15-plan_age)
        age=time.monotonic()-self.confirmed_at
        if not 0 <= age <= 10:
            raise RuntimeError('面板插入确认已过期，未插入')
        return 10-age

    def verify(self, *, planning=True):
        if require_test_lock(self.root, planning=planning) != self.scan:
            raise RuntimeError('锁定停点或停车凭证已变化')
        d, cycle = self.plan, self.scan['cycle_id']
        def read(name):
            return json.loads((self.root/name).read_text())
        if not cycle or read('workflow_cycle.json')['status'] != ('completed' if self.stage=='insertion' else 'started'):
            raise RuntimeError('充电周期所处阶段不正确')
        self.check_expiry()
        selection = read('latest_camera_pose_selection.json')
        if (selection['cycle_id'] != cycle or selection['stage'] != 'camera' or
                selection['status'] != 'accepted'):
            raise RuntimeError('相机测量与本轮不符')
        if self.stage == 'camera':
            if (d.get('scan_source') != lock_source(self.scan) or
                    d['plan_id'] != selection['camera_plan_id'] or d['request_id'] != selection['camera_request_id']):
                raise RuntimeError('相机轨迹不属于本轮锁定停点')
            return
        if cycle != d['cycle_id'] or cycle != self.grant['cycle_id']:
            raise RuntimeError('轨迹和本轮周期不一致')
        if self.stage == 'gun':
            if (self.grant['previous'] != selection['camera_plan_id'] or
                    d['pose_source'] not in ('rgb_pnp_v3','fused_icp_v3') or
                    read('frozen_pnp_v3_request.json')['cycle_id'] != cycle or
                    read('frozen_pnp_v3_socket_target.json')['cycle_id'] != cycle):
                raise RuntimeError('相机到位或 V3 记录不属于本轮')
            from plan_flow_guard import require_verified_execution
            require_verified_execution('camera', self.grant['previous'])
        elif d['source_gun_plan_id'] != self.grant['previous']:
            raise RuntimeError('插入计划不属于刚验收的枪头预备位')

    def advance(self):
        from json_file import write_json
        from plan_flow_guard import require_verified_execution
        require_verified_execution(self.stage, self.plan['plan_id'])
        if require_test_lock(self.root) != self.scan:
            raise RuntimeError('到位后停车状态或本轮记录已变化，停止后续步骤')
        stage = {'camera':'gun', 'gun':'insertion'}[self.stage]
        write_json(self.ticket, dict(self.grant, stage=stage, cycle_id=self.scan['cycle_id'],
                                     previous=self.plan['plan_id']))

    def ask_insertion(self):
        from json_file import write_json
        from view_base import require_base
        ask = self.state.with_suffix('.insert-ask')
        reply = self.state.with_suffix('.insert-reply')
        request = dict(invocation=self.scan['invocation'],identity=self.identity,cycle_id=self.scan['cycle_id'],
                       plan_id=self.plan['plan_id'],depth_mm=self.plan['insertion_depth_mm'],
                       nonce=uuid.uuid4().hex,deadline=time.monotonic()+45.)
        if ask.exists() or reply.exists():
            raise RuntimeError('插入确认已使用或有旧请求，停止')
        print('[插入] 请在面板核对并点「确认插入」或「取消」，45 秒无响应将取消。',flush=True)
        write_json(ask,request)
        try:
            while time.monotonic()<request['deadline']:
                require_base(self.identity)
                if not ask.exists():raise RuntimeError('面板已撤销插入请求')
                if reply.exists():
                    decision=json.loads(reply.read_text())
                    if (decision.get('request') != request or decision.get('approved') is not True or
                            not request['deadline']-45. <= decision['at'] <= time.monotonic() < request['deadline']):
                        raise RuntimeError('插入已取消或确认失效，未发送插入动作')
                    self.confirmed_at=decision['at']
                    return
                time.sleep(.04)
            raise RuntimeError('面板插入确认超时，未发送插入动作')
        finally:
            ask.unlink(missing_ok=True)
            reply.unlink(missing_ok=True)

    def ready(self, node):
        import rclpy
        from view_base import ExpiredFeedback
        from insertion_safety import FeedbackGuard
        from std_srvs.srv import Trigger
        from dobot_msgs_v4.srv import Stop
        from plan_flow_guard import validate_start_positions
        self.node=node
        self.guard=g=FeedbackGuard(node)
        self.latch=node.create_client(Trigger,'/charge_robot/trajectory_adapter_stop')
        self.stop=node.create_client(Stop,'/dobot_bringup_ros2/srv/Stop')
        deadline=time.monotonic()+2.
        self.epoch=None
        verified=first_tick=first_rx=None
        retry_at=0.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
            if g.error or g.adapter_error:
                raise RuntimeError(g.error or g.adapter_error)
            # Only missing updates may wait. Never poll past an observed fault.
            a=g.adapter
            if a:
                if self.epoch is None:self.epoch=a['stop_epoch']
                if (a['stop_epoch']!=self.epoch or a['stop_latched'] or a.get('feed_error')
                        or a['busy'] or a['streaming'] or a['inflight'] or not a['quiescent']):
                    raise RuntimeError('轨迹适配器忙碌、停止状态变化或反馈异常，未发送')
            if not g.feed:
                continue
            if (g.feed.get('EnableStatus')!=1 or g.feed['robot_mode']!=5 or
                    g.feed['ErrorStatus'] or g.feed['CollisionStates'] or
                    max(abs(float(v)) for v in g.feed['qd_actual'])>.1):
                raise RuntimeError('机械臂未静止使能或碰撞报警，未发送')
            actual={f'joint{i+1}':math.radians(q) for i,q in enumerate(g.feed['q_actual'])}
            validate_start_positions(self.plan,[actual[n] for n in self.plan['joint_names']],
                                     math.radians(.1 if self.stage=='insertion' else .5))
            if not a:
                continue
            session,tick=a['source_token']
            if verified is None and session is None and tick is None:
                continue  # The adapter has started, but has no controller feed yet.
            if session!=g.source.session:
                raise RuntimeError('机械臂和适配器的反馈会话不一致，未发送')
            try:
                if verified is None:
                    if (time.monotonic()<retry_at or not self.latch.service_is_ready()
                            or not self.stop.service_is_ready()):
                        continue
                    self.session=session
                    self.verify(planning=False)  # Never block the arm's ROS callbacks.
                    verified=time.monotonic()
                    continue
                # Two frames acquired after parking was checked, with the
                # adapter caught up to at least the first of them.
                rx=g.source.rx_ns/1e9
                if rx<verified:
                    continue
                now=time.monotonic()
                if first_tick is None or now-first_rx>.4:
                    first_tick,first_rx=g.source.tick,rx
                if g.source.tick<=first_tick or tick<first_tick or now-g.adapter_stamp>.5:
                    continue
                g.idle()
                self.check_expiry()
                self.monitor()
                break
            except ExpiredFeedback as exc:
                # Keep draining callbacks while the panel gathers evidence.
                # A withdrawn grant, fault, or spent ticket is never retried.
                if self.stage=='insertion' or time.monotonic()>=exc.deadline or not self.preflight.is_file():
                    raise
                verified=first_tick=None
                retry_at=time.monotonic()+.02
        else:
            raise RuntimeError('未收到连续机械臂反馈、同源适配器心跳或停止服务未就绪')
        if time.monotonic()>=deadline:
            raise RuntimeError('机械臂反馈复核超时，未发送')
        if self.stage != 'insertion':
            if json.loads(self.preflight.read_text()) != self.grant:
                raise RuntimeError('准备期间面板确认已变化，未发送')
            self.preflight.unlink()

    def monitor(self):
        from view_base import require_base
        require_base(self.identity)
        g=self.guard
        g.check()
        if (g.source.session!=self.session or g.feed.get('EnableStatus')!=1 or
                g.adapter['stop_latched'] or g.adapter['stop_epoch']!=self.epoch or g.adapter.get('feed_error') or
                not self.latch.service_is_ready() or not self.stop.service_is_ready()):
            raise RuntimeError('使能、反馈会话或停止通道已变化')

    def send(self, client, goal):
        from insertion_safety import wait_future, stop_and_confirm
        from json_file import write_json
        if self.attempted:
            raise RuntimeError('本阶段已经提交过请求，禁止重发')
        self.monitor()
        self.check_expiry()
        pending=handle=None
        try:
            self.attempted=True
            pending=client.send_goal_async(goal)
            handle=wait_future(self.node,pending,10.,self.monitor)
            if not handle.accepted:return None
            outcome=wait_future(self.node,handle.get_result_async(),180.,self.monitor)
            if outcome.status!=4 or outcome.result.error_code!=0:
                raise RuntimeError('轨迹未成功结束 '+str(outcome.result.error_string))
            return outcome
        except BaseException as error:
            # Keep the ROS context alive until cancellation, independent stop and verification finish.
            saved={sig:signal.signal(sig,signal.SIG_IGN) for sig in INTERRUPTS}
            try:
                try:
                    evidence=stop_and_confirm(self.node,self.guard,handle,None if handle is not None else pending)
                except BaseException as stop_error:
                    evidence=getattr(stop_error,'evidence',dict(confirmed=False,error=repr(stop_error)))
                status='已复核停稳' if evidence.get('confirmed') is True else '停止未确认'
                detail=dict(stage=self.stage,plan_id=self.plan['plan_id'],cycle_id=self.scan['cycle_id'],
                            invocation=self.scan['invocation'],error=repr(error),stop=evidence)
                try:write_json(self.state.with_suffix('.motion-stop'),detail)
                except (OSError,TypeError,ValueError) as exc:status+='，停止记录保存失败 '+str(exc)
            finally:
                for sig,handler in saved.items():signal.signal(sig,handler)
            raise RuntimeError(f'{error}。{status}，请现场核实，禁止直接重试。此阶段的停止锁不能用扫描解锁。') from error
