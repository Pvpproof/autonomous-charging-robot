"""One-shot positioning preview. Only a confirmed result can enter the ROS queue."""
from concurrent.futures import ThreadPoolExecutor
import math
import time
from PyQt5 import QtCore
import charging_robot.navigation.localization_assist as assist

class AssistUi:
    def build_assist(self,row):
        self.assist_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='lidar-fit')
        self.assist_token=None
        self.assist_future=None
        self.assist_preview=None
        self.assist_button=self.button('雷达辅助定位',self.begin_assist,row,True)
        self.accept_button=self.button('确认应用定位',self.accept_assist,row,True)
        self.discard_button=self.button('取消辅助',self.cancel_map_operation,row)
        self.accept_button.hide();self.discard_button.hide()

    def assist_context(self,s,*,keep_preview=False):
        if (self.offline or self.cleanup or self.stopping_backend or self.disconnecting
                or not self.navigation_map_matches() or s.get('map_sha256')!=self.document.fingerprint):
            raise ValueError('请先连接底盘与雷达，启动当前地图的定位与导航')
        if self.docking_active or self.arm_tool_active() or self.keyboard.armed:
            raise ValueError('请先结束键盘操控和机械臂工具')
        if not keep_preview and self.arm_scan_stale():
            raise ValueError('等待机械臂工具状态更新')
        return assist.context(s)

    def begin_assist(self):
        try:token=self.assist_context(self.bridge.snapshot())
        except ValueError as e:self.error(str(e));return
        self.set_view('saved')
        p=self.latest.get('pose') if self.latest.get('pose_age',math.inf)<=1 else self.initial_pose
        if p:self.canvas.fitInView(QtCore.QRectF(p[0]-4,-p[1]-3,8,6),QtCore.Qt.KeepAspectRatio)
        self.canvas.tool('assist')
        self.assist_token=token
        self.assist_deadline=time.monotonic()+60
        self.hint.setText('在车身中线靠后处按下，向车头方向拖动。松开只预览。')
        self.update_navigation_ui()

    def fit_assist(self,seed):
        try:
            token,grid,scans=self.bridge.assist_inputs()
            if token!=self.assist_token or not self.document.contains(*seed[:2]):raise ValueError('底盘或地图状态已变化，请重新定位')
        except ValueError as e:self.clear_assist(str(e));return
        self.assist_seed=seed
        self.assist_future=self.assist_pool.submit(assist.match,self.document,grid,scans,seed)
        self.hint.setText('正在匹配静止雷达和地图，保留当前定位…')

    def clear_assist(self,note=''):
        if self.assist_token is None:return
        self.assist_token=None;self.assist_preview=None
        if self.assist_future:self.assist_future.cancel();self.assist_future=None
        if self.canvas.mode=='assist':self.canvas.tool(None)
        if note:self.hint.setText(note)
        self.repaint_map()

    def update_assist(self):
        reason=''
        try:
            token=self.assist_context(self.latest,keep_preview=self.assist_token is not None)
            if self.assist_token is not None:
                if token!=self.assist_token or self.view_mode!='saved' or self.views.currentIndex()!=0:
                    raise ValueError('地图或停车状态已变化，请重新辅助定位')
                if time.monotonic()>self.assist_deadline:
                    raise ValueError('辅助定位已过期，请重新标记')
                if self.arm_scan_stale():
                    reason='等待机械臂工具状态更新'
                elif self.assist_future and self.assist_future.done():
                    future=self.assist_future;self.assist_future=None
                    result=future.result()
                    self.assist_preview=result
                    self.assist_deadline=time.monotonic()+30
                    x,y,_=result['pose']
                    self.log('辅助定位预览，未发布',seed=self.assist_seed,pose=result['pose'],
                             before_m=result['before'],after_m=result['after'])
                    self.hint.setText('预览 · 黄虚线为粗点，青色为建议位置，橙点为校正后雷达。请核对实际位置及车头。')
                    self.canvas.fitInView(QtCore.QRectF(x-3.5,-y-2.7,7,5.4),QtCore.Qt.KeepAspectRatio)
        except (ValueError,OSError,KeyError,ImportError,RuntimeError) as e:
            reason=str(e)
            if self.assist_token is not None:
                self.clear_assist(reason);self.log('辅助定位取消，未发布',reason=reason)
        active=self.assist_token is not None
        for b in (self.assist_button,self.initial_button,self.apply_initial_button):b.setVisible(not active)
        self.assist_button.setEnabled(not reason and not active)
        self.assist_button.setToolTip(reason or '粗点车身位置并拖出朝向，核对预览后再决定是否使用')
        self.discard_button.setVisible(active)
        self.accept_button.setVisible(self.assist_preview is not None)
        self.accept_button.setEnabled(self.assist_preview is not None and not reason)
        if active:
            self.initial_button.setEnabled(False);self.apply_initial_button.setEnabled(False)
            self.manual_button.setEnabled(False);self.goal_button.setEnabled(False)
            if reason:self.initial_note.setText(reason)
            elif self.assist_preview:
                r=self.assist_preview;x,y,a=r['pose'];u,v,b=self.assist_seed
                self.initial_note.setText('修正 {:.0f} cm / {:+.1f}° · 雷达偏差 {:.1f} → {:.1f} cm'.format(
                    100*math.hypot(x-u,y-v),math.degrees(math.remainder(a-b,2*math.pi)),100*r['before'],100*r['after']))
            else:self.initial_note.setText('正在匹配雷达…' if self.assist_future else '在地图上按住大致位置，向车头拖动')

    def accept_assist(self):
        r=self.assist_preview
        if r is None or self.arm_scan_stale():return
        x,y,a=r['pose']
        if not self.confirm('确认小车停稳，青色车身和车头与实车一致？\nX {:.2f} m，Y {:.2f} m，朝向 {:.1f}°\n只更新本图定位和起点参考，保留充电点与停车保护。'.format(x,y,math.degrees(a))):return
        try:
            if self.arm_scan_stale():
                self.update_assist();return
            self.require_arm_idle()
            if (r is not self.assist_preview or time.monotonic()>self.assist_deadline or
                    self.assist_context(self.bridge.snapshot())!=self.assist_token):
                raise ValueError('预览失效，请重新辅助定位')
        except (OSError,ValueError) as e:self.clear_assist(str(e));return
        self.bridge.commands.put(('assisted_initial',(x,y,a,(self.assist_token,self.assist_deadline))))
        self.clear_assist('已提交定位，请等待定位反馈并核对雷达。')

    def assist_event(self,event):
        if event['event']=='assisted_initial_rejected':
            self.hint.setText(event['reason']);return
        if (event['event']!='initial_pose' or not event.get('assisted') or not self.navigation_map_matches()
                or self.document.fingerprint!=event.get('map_sha256')):return
        pose=(event['x_m'],event['y_m'],event['yaw_rad'])
        self.initial_pose=pose;self.initial_map=(self.document.yaml_path,self.document.fingerprint)
        self.nav_failure_note.clear()
        try:self.start_store().write(self.document.fingerprint,pose,'lidar_assisted')
        except OSError as e:self.error('定位已发布，起点参考保存失败：'+str(e));return
        self.hint.setText('辅助定位已发布，请核对橙色雷达点与墙体是否重合。未发送导航目标。')
