"""Independent terminal tools. Tool outcomes never grant or revoke a route."""
from charging_robot.paths import PROJECT_ROOT
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time
import uuid
from PyQt5 import QtCore, QtWidgets as W
import charging_robot.ui.panel_style as ui
from charging_robot.arm.arm_tools_guard import base_tool_reason, independent_tool_reason
from charging_robot.arm.arm_process_guard import active_arm_tools, SETUP_ACTIONS
from charging_robot.shared.model import write_json
import charging_robot.arm.view_base as view_base
import charging_robot.arm.arm_approval as arm_approval


# Match the device indicators in app.update_devices_ui. A ROS bridge exists
# even when the operator has not connected the chassis.
DEVICE_NODES = {'lslidar_driver_node','ychd_robot_node','ychd_robot',
                'charging_control_arbiter','charging_raw_odom_relay'}


class DetachedTool:
    def __init__(self,pid):self.pid=pid;self.active=True
    def state(self):return 2 if self.active else 0


class ArmToolsUi:
    arm_scan_test = False
    arm_idle_at = None

    def init_arm_tools(self):
        self.arm_live = None
        self.arm_finished_scan = None
        self.arm_missed_scan = None
        self.arm_view_error = None
        self.arm_process = None
        self.arm_invocation = None
        self.arm_action = None
        self.arm_observe = False
        self.view_proof = None
        self.insert_dialog = None
        self.insert_request = None
        self.arm_waiting_hold = False
        self.arm_waiting_pause = False
        self.arm_status_path = None
        self.arm_deadline = None
        self.arm_external_active=True;self.arm_scan_at=-float('inf');self.arm_launch_grace=0.
        self.arm_scanner=ThreadPoolExecutor(max_workers=1,thread_name_prefix='arm-presence')
        self.arm_scan=None

    def build_arm_tools_ui(self, layout):
        box = layout
        row = W.QHBoxLayout();box.addLayout(row)
        self.arm_bringup_button = self.button('连接机械臂', lambda:self.start_arm_tool('bringup'), row)
        self.arm_disconnect_button = self.button('断开机械臂', lambda:self.start_arm_tool('disconnect'), row)
        row = W.QHBoxLayout();box.addLayout(row)
        self.arm_enable_button = self.button('使能', lambda:self.start_arm_tool('enable'), row)
        self.arm_disable_button = self.button('取消使能', lambda:self.start_arm_tool('disable'), row)
        self.arm_setup_buttons = (self.arm_bringup_button,self.arm_disconnect_button,self.arm_enable_button,self.arm_disable_button)
        row = W.QHBoxLayout();box.addLayout(row)
        self.arm_test_button = self.button('运行测试  TEST', lambda:self.start_arm_tool('test'), row, True)
        self.arm_observe_button = self.button('仅固定扫描', lambda:self.start_arm_tool('test',observe=True), row)
        ui.decorate(self.arm_test_button,'play','#ffffff',16)
        self.arm_disable_button.setProperty('role','soft')
        self.view_timer = QtCore.QTimer(self.arm_observe_button)
        self.view_timer.timeout.connect(self._refresh_view)
        self.arm_home_button = self.button('退枪 / 回位  HOME', lambda:self.start_arm_tool('home'), box)
        ui.decorate(self.arm_home_button,'home')
        self.arm_note = W.QLabel('测试在面板确认，固定扫描按终端提示确认。')
        self.arm_note.setProperty('role','notice')
        self.arm_note.setWordWrap(True);box.addWidget(self.arm_note)
        self.docking_release_button = self.button('已收拢，释放底盘', self.release_arm_hold, box)
        self.docking_release_button.setToolTip('现场确认已停稳收拢、枪头退出且线缆安全后释放底盘。不会自动移动，也不会清除控制故障。')
        self.docking_release_button.setProperty('role','warn')
        warning=W.QHBoxLayout();warning.setSpacing(6);box.addLayout(warning)
        warning.addWidget(ui.icon_label('alert','#983d18',16))
        label=W.QLabel('停止底盘不会停止机械臂。');label.setProperty('role','warning');warning.addWidget(label,1)
        self.docking_button = self.arm_test_button  # Common base-conflict button list.

    def build_arm_status_ui(self,layout):
        row=W.QHBoxLayout();layout.addLayout(row);row.setContentsMargins(8,6,8,6);row.setSpacing(8)
        self.arm_lock_label=W.QLabel()
        self.arm_icp_label=W.QLabel()
        for label in (self.arm_lock_label,self.arm_icp_label):
            label.setObjectName('lockStatus');label.setTextFormat(QtCore.Qt.PlainText)
            label.setAlignment(QtCore.Qt.AlignCenter);label.setWordWrap(True)
            row.addWidget(label,1)
        self.arm_lock_label.setToolTip('显示机械臂适配器的保护锁。未锁不代表已停稳或允许动作。没有实时反馈时无法确认。')
        self.arm_icp_label.setToolTip('仅显示本次定位进度。ICP 锁定表示找到了充电口，不代表机械臂保护锁状态。')
        if not self.offline:
            from charging_robot.arm.arm_live_status import LiveStatus
            self.arm_live=LiveStatus(self)
        self._update_arm_status()

    def _update_arm_status(self):
        invocation=self.arm_invocation if self.arm_observe else self.arm_finished_scan
        view=self.arm_live.read(invocation) if self.arm_live else {}
        self.arm_finished_scan=None
        # Display only. Never infer an unlock from a terminal report or a missing heartbeat.
        protection=view.get('protection')
        if protection=='locked':
            hint={'home':'先 home','disable':'需取消使能'}.get(view.get('recovery'),'现场核查')
            lock,color='已锁 · '+hint,'danger'
        elif protection=='released':
            lock,color='已解除 · 适配器退出','quiet'
        elif protection=='unlocked':
            lock,color='未锁','quiet'
        else:
            lock='未知 · '+('适配器离线' if protection=='inactive' else '无有效反馈')
            color='warn'
        phase=view.get('icp','unknown' if invocation else 'idle')
        # A short final failure can fall between two UI ticks. Keep only that
        # result for this invocation, never an old pose lock or protection state.
        if invocation and phase=='unlocked':self.arm_missed_scan=invocation
        if not self.arm_observe:
            phase='missed' if self.arm_missed_scan and self.arm_missed_scan==self.arm_invocation else 'idle'
        direction={'left':'左前','center':'正前','right':'右前'}.get(view.get('direction'))
        if direction and view.get('forward_mm'):
            direction+=' '+str(view['forward_mm'])+' mm'
        if direction and view.get('contacts'):
            direction='触点粗找 · '+direction
        icp={'idle':'待机','home':'原位观察','locked':'已锁定','unlocked':'未锁定',
             'handoff':'本轮已锁定 · 已交接',
             'ready':('准备'+direction) if direction else '方向待确认',
             'moving':(direction or '移动中')+' · 暂停定位','recheck':'停稳重看','missed':'本轮未锁定'}.get(phase,'未知 · 无有效反馈')
        icp_color={'locked':'good','unlocked':'warn','missed':'warn','idle':'quiet','unknown':'warn'}.get(phase,'active')
        for label,text,tint in ((self.arm_lock_label,'机械臂保护锁  '+lock,color),
                                (self.arm_icp_label,'ICP 定位  '+icp,icp_color)):
            if text!=label.text():
                label.setText(text)
                ui.tag(label,tint)

    def arm_tool_active(self):
        return bool(self.arm_waiting_hold or self.arm_waiting_pause or
                    (self.arm_process is not None and self.arm_process.state()!=QtCore.QProcess.NotRunning) or self.arm_external_active)

    def arm_scan_stale(self):
        return self.arm_idle_at is not None and time.monotonic()-self.arm_idle_at>1.

    def arm_tool_busy(self):
        return self.arm_tool_active() or self.arm_scan_stale()

    def require_arm_idle(self):
        # Collect completed scans before judging what the dialog displayed.
        self.refresh_arm_presence()
        if self.arm_tool_active():
            raise ValueError('机械臂工具或暂停请求仍在运行，请先核实')
        if self.arm_scan_stale():
            raise ValueError('机械臂工具状态正在刷新，未执行本次操作')
        started=time.monotonic()
        running=active_arm_tools()
        if running:
            self.log('arm_tool_process_detected',processes=running)
            raise ValueError(f'检测到 {len(running)} 个机械臂工具进程，请先核实')
        # Time the new, synchronous check against its own start. An older
        # empty result expiring while this check runs is irrelevant.
        if time.monotonic()-started>1.:
            raise ValueError('本次机械臂工具检查超过 1 秒，未执行操作')
        self.arm_idle_at=started

    def _arm_base_snapshot(self):
        if self.bridge:
            return self.bridge.arm_hold_snapshot()
        return self.latest

    def _test_has_base(self, state):
        return bool(self.bridge and (getattr(self,'base_process',None) is not None or
                    state.get('odom_age',float('inf'))<=1 or state.get('scan_age',float('inf'))<=1 or
                    not DEVICE_NODES.isdisjoint(state.get('nodes',()))))

    def _route_wait(self):
        # update_route finishes the stopped record and return candidate on this UI thread.
        session=getattr(self,'chassis_session',None)
        if session and session.core.phase in ('outbound','arrival_check'):
            return '等待底盘停稳并保存去程记录，完成后请核对返程提示。'

    def _hold_base(self,independent=False,action=None):
        wait=self._route_wait()
        if wait and action!='disable':raise ValueError(wait)
        if self.bridge:
            if independent:self.bridge.begin_independent_arm_hold()
            else:self.bridge.begin_arm_hold()
        self.docking_active = True
        write_json(self.docking_marker, dict(active=True, session=self.session,
                                             scope='independent_arm_tools'))
        self.keyboard.disarm('机械臂工具占用底盘')

    def start_arm_tool(self, action, *, observe=False):
        if action not in (*SETUP_ACTIONS,'test','home') or (observe and action!='test'):
            raise ValueError('未知机械臂工具')
        if self.offline or self.cleanup:
            return
        if self.arm_tool_busy():
            self.error('已有工具或暂停请求运行中');return
        try:
            state=self._arm_base_snapshot()
            reason=independent_tool_reason(state)
            if reason:raise ValueError(reason)
            scan_test=action=='test' and not observe and self._test_has_base(state)
            if observe or scan_test:
                if not self.bridge:raise ValueError('固定扫描需要已连接的底盘')
                preview=view_base.evidence(state,'preview',held=False)['identity']
                text=('确认开始本轮 test，自动执行观察、相机预对准和枪头预备？' if scan_test else '只做固定扫描？')
                text+=('\n请确认底盘停稳、机械臂在 home、枪头已退出、样件固定且未通电。'
                       '\n原位稳定锁定就不换位。选步留 200 毫米，移动中全图最近点须 ≥ 150 毫米加剩余前移量。'
                       '\n未锁定或反复丢锁时，按唯一稳定的口沿选择左前、正前或右前。'
                       '\n只走一段，镜头横移最多 40 毫米，沿镜头前移 50～130 毫米，优先靠近。'
                       '\n按 Home 估算抬高约 9～30 毫米，最长斜线约 145 毫米。只调整观察位。'
                       '\n新增路线按需增加第 2、3 关节行程，最多 31°、36°，其余仍为 18°。'
                       '\n找口最高 11 毫米/秒。移动中保持深度保护，停稳再做 ICP。'
                       '\n请检查整臂、枪体、支架、线缆和下方盲区，确认周围无人、急停可用。')
                text+=('\n口沿不全时允许按触点排列和局部深度选择观察方向，停稳后仍须 ICP 锁定。'
                       '\n选择“是”后，前 45 秒内可自动观察一次。锁定后将在本轮确认起 120 秒内'
                       '\n按顺序自动执行 ICP 预对准和 V3 枪头预备，不再等回车。请留在现场。'
                       '\n插入前还需在面板单独确认。规划或复核失败即中止，不自动重试或回位。' if scan_test else
                       '\n核对路线后，按终端提示输入 S 加前移毫米数，直接回车取消。'
                       '\n独立扫描到此结束，不接 test、不插入、不回位。')
                if not self.confirm(text):return
                if scan_test:self.scan_confirmed_at=time.monotonic()
            elif action not in SETUP_ACTIONS:
                text=('请确认底盘与机械臂停稳、其他控制已停用、工作区无人、急停可用。'
                      '\n底盘反馈缺失时无法验证停稳，软件停车不控制机械臂。')
                if action=='home':
                    context=arm_approval.home_context()
                    text=('确认执行 Home？选择“是”后正常回位无需再按 Enter。\n'+text+
                          '\n可能先沿原轴退枪，再回初始位。请确认接口已断电、锁扣已解除，整段路径安全。'
                          '\n插入结果不明时仍需现场处理。扫描锁仅在回位停稳且未使能后复核。')
                else:text='打开独立 test？未连接底盘，不扫描，仍需在终端逐段确认。\n'+text
                if not self.confirm(text):return
                if action=='home':
                    if arm_approval.home_context()!=context:raise ValueError('退枪记录已变化，请重新核实')
                    self.home_grant=dict(kind='home_with_retreat',context=context,approved_at=time.monotonic())
            self.require_arm_idle()
            if action=='home':
                reason=independent_tool_reason(self._arm_base_snapshot())
                if reason:raise ValueError(reason)
            if action=='test':
                state=self._arm_base_snapshot()
                if not observe and scan_test!=self._test_has_base(state):
                    raise ValueError('底盘连接状态已变化，请重新选择 test')
                if observe or scan_test:
                    if not self.bridge or view_base.evidence(state,'preview',held=False)['identity']!=preview:
                        raise ValueError('底盘停稳区间或控制权已变化，请重新确认')
            self._hold_base(independent=True,action=action)
            self.arm_action=action;self.arm_invocation=uuid.uuid4().hex
            self.arm_view_error=None
            self.arm_note.setToolTip('')
            self.arm_observe=observe or scan_test
            self.arm_scan_test=scan_test
            self.arm_status_path=self.logdir/('arm-tool-'+self.arm_invocation+'.json')
            if self.arm_observe:
                self.view_lock_at=time.monotonic()
                self.view_identity=view_base.evidence(self._arm_base_snapshot(),self.arm_invocation)['identity']
                if self.view_identity!=dict(preview,invocation=self.arm_invocation):
                    raise ValueError('底盘占用时停稳区间或控制权已变化，请重新确认')
                self.arm_deadline=self.view_lock_at+3.
                self.arm_waiting_hold=True
                self.arm_note.setText('固定扫描 · 正在核对底盘停稳反馈')
                self.update_arm_tools_ui()
                return
            self._launch_arm_tool()
            self.log('independent_arm_tool_requested',action=action,invocation=self.arm_invocation)
        except (OSError,ValueError,RuntimeError) as error:
            self.arm_waiting_hold=False
            self._end_view()
            self.error('工具未启动：'+str(error))
        self.update_arm_tools_ui()

    def _launch_arm_tool(self):
        script=PROJECT_ROOT/'arm_tool_terminal.py'
        # gnome-terminal parses argv in the host locale, which can fall back to C.
        title='charge_robot observe' if self.arm_observe else 'charge_robot '+self.arm_action
        flags=['--observe'] if self.arm_observe else []
        if self.arm_scan_test:
            title='charge_robot test --scan-test'
            flags=['--scan-test']
        if self.arm_action=='home':
            write_json(self.arm_status_path.with_suffix('.home-once'),dict(self.home_grant,invocation=self.arm_invocation))
            self.home_grant=None
        ok,pid=QtCore.QProcess.startDetached('gnome-terminal',
            ['--wait','--title='+title,'--','/usr/bin/python3',
             str(script),self.arm_action,'--state',str(self.arm_status_path),
             '--invocation',self.arm_invocation]+flags,str(script.parent))
        if not ok:
            if self.arm_action=='home':self.arm_status_path.with_suffix('.home-once').unlink(missing_ok=True)
            raise OSError('无法打开独立终端；底盘继续保持停车')
        self.arm_process=DetachedTool(pid);self.arm_launch_grace=time.monotonic()+5.
        label='test + 固定扫描' if self.arm_scan_test else '固定扫描' if self.arm_observe else self.arm_action
        self.arm_note.setText(label+' 独立终端运行中；关闭面板不会停止机械臂')

    def _view_revoked(self, reason):
        last=None
        if self.view_proof:
            self.view_proof.failure=self.view_proof.failure or reason
            reason=self.view_proof.failure
            last=self.view_proof.last
        self.log('arm_view_proof_revoked',invocation=self.arm_invocation,reason=reason,
                 witness=last and last['arbiter'].get('parking_witness'))
        self.arm_note.setToolTip(reason)
        if reason.startswith('底盘反馈过期或时间异常（'):
            reason='底盘反馈超时或时间异常，悬停看详情'
        self.arm_view_error='停车凭证已撤销，请现场核实。'+reason
        self.arm_note.setText(self.arm_view_error)

    def _insert_prompt(self):
        path=self.arm_status_path.with_suffix('.insert-ask')
        if self.insert_request is not None:
            if self.insert_dialog and (not path.exists() or time.monotonic()>=self.insert_request['deadline']):
                self.insert_dialog.reject()
            return
        if not path.exists():return
        request=json.loads(path.read_text())
        if (not isinstance(request,dict) or request.get('invocation')!=self.arm_invocation
                or request.get('identity')!=self.view_identity or type(request.get('depth_mm')) not in (int,float)
                or not 0 < request['deadline']-time.monotonic() <= 45
                or not 0 < request['depth_mm'] <= 75 or not request['plan_id'] or not request['nonce']):
            raise RuntimeError('插入请求过期或与本轮不符')
        self.insert_request=request
        box=self.insert_dialog=W.QMessageBox(self)
        box.setWindowTitle('test · 最后确认')
        box.setText('沿枪轴再插入 %.1f 毫米？'%request['depth_mm'])
        box.setInformativeText('请现场核对枪尖与接口对正、样件未通电且稳定、路径无人无阻挡，急停可用。'
            '\n没有接触力检测。取消或 45 秒未确认将留在预备位，不自动回位。')
        box.setStandardButtons(W.QMessageBox.Yes|W.QMessageBox.No)
        box.button(W.QMessageBox.Yes).setText('确认插入')
        box.button(W.QMessageBox.No).setText('取消')
        box.setDefaultButton(W.QMessageBox.No)
        box.setEscapeButton(W.QMessageBox.No)
        def answer(_):
            box.deleteLater()
            if self.insert_dialog is not box:return
            self.insert_dialog=None
            try:
                report=self._arm_report()
                if (not self.arm_scan_test or not self.arm_observe or not self.view_proof
                        or self.cleanup or not self.docking_active or not self.bridge
                        or request['invocation']!=self.arm_invocation or request['identity']!=self.view_identity
                        or path!=self.arm_status_path.with_suffix('.insert-ask')
                        or report.get('phase')!='running' or report.get('scan_test') is not True or not path.exists()
                        or time.monotonic()>=request['deadline']):return
                self.view_proof.check()
                if json.loads(path.read_text())!=request:raise RuntimeError('插入请求已更换')
                yes=box.clickedButton() is box.button(W.QMessageBox.Yes)
                at=time.monotonic()
                if at>=request['deadline']:return
                write_json(path.with_suffix('.insert-reply'),dict(request=request,approved=yes,at=at))
                self.log('panel_insertion_decision',invocation=self.arm_invocation,approved=yes,plan_id=request['plan_id'])
            except (OSError,ValueError,RuntimeError) as error:
                self._view_revoked(str(error));self._end_view()
        box.finished.connect(answer)
        box.open()
        box.raise_()
        box.activateWindow()

    def _end_view(self):
        if self.arm_observe:
            self.view_timer.stop()
            self.arm_finished_scan=self.arm_invocation
            self.arm_observe=False
            if self.arm_scan_test:
                box=self.insert_dialog
                self.insert_dialog=self.insert_request=None
                if box:box.reject()
                for suffix in ('.scan-once','.test-step','.test-preflight','.insert-ask','.insert-reply'):
                    try:self.arm_status_path.with_suffix(suffix).unlink(missing_ok=True)
                    except OSError:pass
            self.arm_scan_test=False
            try:
                if self.view_proof:
                    if self.bridge:self.bridge.parking.proof=None
                    self.view_proof.close()
                    if self.view_proof.recovered:
                        self.log('arm_view_feedback_renewed',invocation=self.arm_invocation,
                                 count=self.view_proof.recovered,last=self.view_proof.last_recovery)
                    # A failed terminal can finish before the next proof timer tick.
                    if self.view_proof.failure and not self.arm_view_error:
                        self._view_revoked(self.view_proof.failure)
                    self.view_proof=None
                else:view_base.proof_path(self.arm_status_path).unlink(missing_ok=True)
            except OSError:pass  # Unrefreshed evidence expires independently.

    def _refresh_view(self):
        if not self.arm_observe:return
        try:
            if not self.bridge or self.cleanup or not self.docking_active:
                raise RuntimeError('底盘连接或占用已失效')
            if self._arm_report().get('phase') in ('returned','uncertain','cancelled'):
                self._end_view();return
            if not self.arm_waiting_hold:
                if self.view_proof.check(planning=self.arm_scan_test) is False:return
                if self.arm_scan_test:self._insert_prompt()
                return
            if time.monotonic()>self.arm_deadline:raise RuntimeError('底盘停车确认超时')
            if self._arm_base_snapshot()['arbiter']['output_monotonic_s']<=self.view_lock_at:return
            if self._route_wait() or active_arm_tools():
                raise ValueError('底盘任务或其他机械臂工具运行中')
            self.view_proof=view_base.ParkingProof(self.arm_status_path,self.view_identity,
                                                  self.bridge.arm_hold_snapshot)
            self.view_proof.start()
            if self.view_proof.last['arbiter']['output_monotonic_s']<=self.view_lock_at:
                raise RuntimeError('未核实本轮停车反馈')
            self.arm_waiting_hold=False
            if self.arm_scan_test:
                self.bridge.parking.proof=self.view_proof
                write_json(self.arm_status_path.with_suffix('.scan-once'),
                           dict(identity=self.view_identity,approved_at=self.scan_confirmed_at,
                                kind='single_observation_130_150',contact_hint=True))
                arm_approval.issue_test(self.arm_status_path,self.view_identity,self.scan_confirmed_at)
            self._launch_arm_tool()
            self.view_timer.start(60)
            self.log('independent_arm_view_requested',invocation=self.arm_invocation,scan_test=self.arm_scan_test)
        except (OSError,ValueError,RuntimeError,KeyError,TypeError) as error:
            self.arm_waiting_hold=False
            self._view_revoked(str(error))
            self._end_view()

    def refresh_arm_presence(self):
        if self.arm_scanner is None:return
        now=time.monotonic()
        if self.arm_scan is not None:
            future,process,token=self.arm_scan
            if not future.done():return
            self.arm_scan=None
            if process is not self.arm_process or token!=self.arm_invocation:
                self.arm_external_active=True
            else:
                try:self.arm_external_active=bool(future.result())
                except OSError:self.arm_external_active=True
                # A late empty result cannot authorize an action or close a terminal.
                if not self.arm_external_active:
                    self.arm_idle_at=max(self.arm_idle_at or 0.,self.arm_scan_at)
                if (process is not None and process.state()!=0 and not self.arm_external_active
                        and not self.arm_scan_stale() and self.arm_scan_at>=self.arm_launch_grace):
                    process.active=False
                    self._arm_tool_finished(token,None,None)
            if self.arm_external_active:self.arm_idle_at=None
        if self.arm_scan is None and now-self.arm_scan_at>=.5:
            self.arm_scan_at=now
            # Only procfs reads run off-thread. Qt and tool state stay on the GUI thread.
            self.arm_scan=(self.arm_scanner.submit(active_arm_tools),self.arm_process,self.arm_invocation)

    def close_arm_presence(self):
        self._end_view()
        self.arm_scanner.shutdown(wait=False,cancel_futures=True)
        self.arm_scanner=None
        self.arm_scan=None

    def _arm_tool_error(self, token, error):
        if token!=self.arm_invocation:return
        self.arm_note.setText('终端启动或通信异常；底盘保持占用')
        self.log('independent_arm_terminal_error',invocation=token,error=int(error))

    def _arm_tool_finished(self, token, code, status):
        if token!=self.arm_invocation:return
        self._end_view()
        report=self._arm_report()
        phase=report.get('phase')
        message=report.get('message') if phase in ('returned','uncertain','cancelled') else None
        if phase=='returned' and report.get('returncode')==0:
            message=message or '终端已退出；确认收拢后可释放底盘'
        self.arm_note.setText(self.arm_view_error or message or '终端已退出，操作结果未确认，请现场核实。')
        self.log('independent_arm_terminal_closed',invocation=token,exit_code=code,
                 report_phase=phase,command_returncode=report.get('returncode'),
                 physical_stop_verified=False,route_preserved=True)
        self.update_arm_tools_ui()

    def _arm_report(self):
        if self.arm_status_path:
            try:d=json.loads(self.arm_status_path.read_text())
            except (OSError,ValueError):return {}
            if d.get('invocation')==self.arm_invocation and d.get('action')==self.arm_action:return d
        return {}

    def tick_arm_tools(self):
        self.refresh_arm_presence()
        if self.arm_waiting_hold and self.arm_observe:
            self._refresh_view()
        elif self.arm_waiting_hold:
            s=self._arm_base_snapshot();reason=base_tool_reason(s,held=True)
            if reason or time.monotonic()>self.arm_deadline:
                self.arm_waiting_hold=False
                self.arm_note.setText('未启动：'+str(reason or '停车确认超时')+'；底盘保持占用')
            elif s.get('hold_feedback_confirmed'):
                self.arm_waiting_hold=False
                if self.arm_action is None:
                    try:
                        self.bridge.request_nav2_pause();self.arm_waiting_pause=True
                    except ValueError as error:self.arm_note.setText('导航暂停未完成：'+str(error))
                else:self._launch_arm_tool()
        if self.arm_waiting_pause:
            p=self.bridge.snapshot().get('nav2_pause',{})
            if p.get('phase') in ('authorized','failed','cancelled'):
                self.arm_waiting_pause=False
                self.arm_note.setText('导航计算已暂停；底盘保持占用' if p['phase']=='authorized' else
                                      '导航暂停失败：'+str(p.get('reason')))
        # Status is informational only: never clears a lock, cancels a route,
        # starts another tool or issues any base command.
        if self.arm_tool_busy() and self.arm_status_path and not self.arm_view_error:
            d=self._arm_report()
            if d:
                labels={'checking':'检查已有进程','running':'终端运行中','returned':'命令返回；关闭终端后确认收拢',
                        'uncertain':'命令失败或中断；现场核实机械臂'}
                self.arm_note.setText(d.get('message') or labels.get(d.get('phase'),'等待终端状态'))
        self.update_arm_tools_ui()

    def release_arm_hold(self):
        if self.offline or not self.docking_active:return
        if self.arm_tool_busy():self.error('先结束工具终端或等待暂停请求结束');return
        try:
            if not self.confirm('确认机械臂已经停止并收拢、枪头完全退出、线缆安全，释放底盘？\n'
                                '不要求test/home成功；释放后不会自动移动。'):return
            self.require_arm_idle()
            if self.bridge:self.bridge.release_docking()
            self.docking_active=False
            write_json(self.docking_marker,dict(active=False,session=self.session))
            self.arm_note.setToolTip('')
            self.arm_note.setText('工具占用已释放，未自动恢复任何底盘任务。')
            self.log('independent_arm_base_released',route_preserved=True,automatic_resume=False)
        except (OSError,ValueError,RuntimeError) as error:self.error(str(error))
        self.update_navigation_ui();self.update_return_ui()

    def pause_navigation_compute(self):
        if self.offline or not self.bridge or self.cleanup:return
        if self.arm_tool_busy():self.error('工具或暂停请求运行中');return
        if not self.confirm('只暂停导航计算，保留定位、底盘与原始里程计；不启动机械臂。'):return
        try:
            self.require_arm_idle()
            self._hold_base();self.arm_action=None;self.arm_status_path=None
            self.arm_waiting_hold=True;self.arm_deadline=time.monotonic()+3.
        except (OSError,ValueError) as error:self.error(str(error))

    def note_base_stop(self, reason):
        self._end_view()
        # Base stop/cancel actions do not drive, restart or cancel arm scripts.
        # A tool not yet launched is different: operator interruption must not
        # leave a delayed launch queued behind a later feedback callback.
        if self.arm_waiting_hold or self.arm_waiting_pause:
            if self.arm_waiting_pause and self.bridge:
                self.bridge.cancel_nav2_pause(reason)
            self.arm_waiting_hold=False;self.arm_waiting_pause=False
            self.arm_invocation=None
            self.arm_note.setText('等待已取消；未启动机械臂，底盘保持占用')
        if self.arm_tool_busy():
            self.log('base_action_during_arm_tool',reason=reason,arm_stop_confirmed=False)

    def update_arm_tools_ui(self):
        if not hasattr(self,'arm_test_button'):return
        self.refresh_arm_presence()
        if hasattr(self,'arm_lock_label'):self._update_arm_status()
        state=self._arm_base_snapshot()
        reason=independent_tool_reason(state)
        eligible=not self.offline and not self.cleanup and not self.arm_tool_busy() and reason is None
        wait=self._route_wait()
        scan_test=self._test_has_base(state)
        title='运行测试  TEST' if self.offline else ('联动 TEST' if scan_test else '独立 TEST')
        if self.arm_test_button.text()!=title:self.arm_test_button.setText(title)
        if not self.arm_tool_busy() and not self.docking_active:
            mode='最多自动观察一次，插入前单独确认。' if scan_test else '底盘未连接，独立测试不自动靠近。'
            self.arm_note.setText('离线预览' if self.offline else reason or wait or mode)
        for button in self.arm_setup_buttons:
            tip = ('先取消使能并停稳。只断开机械臂驱动和空闲轨迹适配器，保留底盘连接。'
                   if button is self.arm_disconnect_button else '在独立终端确认一次，其他内容取消。底盘保持占用。')
            blocked=wait if button is not self.arm_disable_button else None
            button.setEnabled(eligible and not blocked);button.setToolTip(reason or blocked or tip)
        self.arm_home_button.setEnabled(eligible and not wait)
        self.arm_home_button.setToolTip(reason or wait or '面板确认后可能先退枪再回位，正常情况无需回车。')
        view_reason=reason or wait or ('固定扫描需要已连接的底盘' if not self.bridge else None)
        if not view_reason:
            try:view_base.evidence(state,'preview',held=False)
            except RuntimeError as error:view_reason=str(error)
        test_reason=view_reason if scan_test else reason or wait
        self.arm_test_button.setEnabled(eligible and not test_reason)
        self.arm_test_button.setToolTip(test_reason or ('本轮确认后最多观察一段，自动预对准和枪头预备。插入需在面板单独确认。'
                                                        if scan_test else '未连接底盘，使用普通 test，不会扫描。'))
        self.arm_observe_button.setEnabled(eligible and not view_reason)
        self.arm_observe_button.setToolTip(view_reason or '未使能只观察。按终端提示输入 S 加前移毫米数，最多一段，直接回车取消。停稳后重做 ICP。不接 test。')
        self.docking_release_button.setEnabled(self.docking_active and not self.offline and not self.arm_tool_busy())
        self.pause_nav_button.setEnabled(not self.offline and self.mode=='navigation' and eligible and not wait and
                                        base_tool_reason(state) is None and
                                        self.latest.get('nav2_pause',{}).get('phase','idle')=='idle')
        if self.docking_active:
            for button in (self.manual_button,self.connect_button,self.disconnect_button,self.nav_button,
                           self.mapping_button,self.initial_button,self.apply_initial_button,self.go_button,
                           self.free_go_button,self.recovery_button,self.stop_button,self.return_button):
                button.setEnabled(False)
