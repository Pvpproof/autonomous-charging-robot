#!/usr/bin/env python3
"""Independent charging-navigation desktop. Hardware starts only on a user click."""
from charging_robot.paths import PROJECT_ROOT
import argparse
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from PyQt5 import QtCore, QtGui, QtWidgets as W
import charging_robot.ui.panel_style as ui
from charging_robot.ui.canvas import MapCanvas
from charging_robot.ui.camera_page import CameraPage
from charging_robot.ui.teleop import KeyboardPad, SPEEDS_M_S
from charging_robot.control.process_control import find_services, remaining, send_signal, shutdown_targets
from charging_robot.shared.model import MapDocument, Stations, write_json, import_map_copy
from charging_robot.shared.docking_state import readiness, goal_error
from charging_robot.ui.power_status import power_text
from charging_robot.returning.route_cycle import StartStore, CycleError
from charging_robot.returning.chassis_route import ChassisSession
from charging_robot.returning.raw_odom_mode import RawChassisSession, SOURCE, raw_timing, scope, sample_now
from charging_robot.control.control_causes import fault_detail, recovery_hint
from charging_robot.ui.assist_ui import AssistUi
from charging_robot.ui.navigation_status import navigation_reasons, button_status
from charging_robot.navigation.wall_band import conflicts, rectangles
from charging_robot.returning.session_revalidation import load_source
from charging_robot.ui.return_hold_pad import ReturnStartPad
from charging_robot.ui.arm_tools_ui import ArmToolsUi
from charging_robot.arm.arm_process_guard import active_arm_tools
from charging_robot.returning.return_readiness import return_reasons

ROOT=PROJECT_ROOT
DEVICE_NODES=('lslidar_driver_node','ychd_robot_node','ychd_robot','charging_control_arbiter','charging_raw_odom_relay')


class CompactReturnPad(ReturnStartPad):
    def __init__(self,parent=None):
        super().__init__(parent)
        self.set_running(False)

    def set_running(self,value):
        super().set_running(value)
        self.button.setText('返程运行中' if self.running else '开始返程')


class Window(AssistUi, ArmToolsUi, W.QMainWindow):
    def __init__(self,offline=False):
        super().__init__()
        self.setAttribute(QtCore.Qt.WA_DeleteOnClose)
        self.offline=offline;self.bridge=None;self.backend=None;self.base_process=None;self.saver=None;self.mode=None
        self.disconnecting=False
        self.disconnect_retry_at=math.inf;self.feedback_clear_at=0.
        self.view_mode='saved';self.live_document=None;self.active_fingerprint=None
        self.initial_pose=None;self.initial_map=None;self.backend_failure='';self.stopping_backend=False
        self.nav_output_buffer=''
        self.cleanup=None;self.allow_close=False
        self.docking_active=False;self.docking_process=None;self.chassis_session=None
        self.imported_return_plan=None
        self.document=None;self.stations=None;self.target=None;self.free_goal=None;self.live_seq=-1;self.latest={}
        self.pending_goal=None;self.active_map=None;self.last_state=None;self.latest_map_seen=0
        self.form_dirty=False;self.loading_fields=False;self.editing_index=-1
        self.graph_ready=False;self.session=time.strftime('%Y%m%d_%H%M%S')+'_'+str(os.getpid())
        for name in ('maps','logs','config'): (ROOT/name).mkdir(exist_ok=True)
        self.docking_marker=ROOT/'config'/'docking_hold.json'
        if self.docking_marker.exists():
            try:self.docking_active=bool(json.loads(self.docking_marker.read_text())['active'])
            except (OSError,ValueError,KeyError):self.docking_active=True
        self.motion_recovery_marker=ROOT/'config'/'motion_recovery.json'
        self.saved_motion_recovery=False
        # A previous window's ordinary stop is not a persistent movement lock.
        # Current backend/arbiter state is still checked before any new intent.
        self.logdir=ROOT/'logs'/self.session;self.logdir.mkdir()
        self.events=(self.logdir/'events.jsonl').open('a',encoding='utf-8')
        self.console=(self.logdir/'backend.log').open('a',encoding='utf-8')
        self.setWindowTitle('充电导航工作台'+(' · 离线预览' if offline else ''))
        self.resize(1380,880);self.setMinimumSize(1100,760)
        self.init_arm_tools()
        self.build_ui()
        self.cleanup_timer=QtCore.QTimer(self);self.cleanup_timer.timeout.connect(self.poll_cleanup);self.cleanup_timer.setInterval(250)
        if not offline:
            from charging_robot.control.ros_bridge import Bridge
            self.bridge=Bridge(docking_hold=self.docking_active,recovery_required=self.saved_motion_recovery)
        self.manual_timer=QtCore.QTimer(self);self.manual_timer.timeout.connect(self.manual_heartbeat);self.manual_timer.start(50)
        QtWidgetsApp=W.QApplication.instance()
        QtWidgetsApp.applicationStateChanged.connect(self.application_state)
        self.refresh_maps()
        self.panel_prefs={}
        prefs=ROOT/'config'/'panel.json'
        if prefs.exists():
            try:
                self.panel_prefs=json.loads(prefs.read_text())
                previous=self.panel_prefs['last_map']
                if Path(previous).exists():self.load_map(previous)
            except (ValueError,KeyError,OSError) as error:self.log('无法恢复上次地图：'+str(error))
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(200)
        self.update_navigation_ui()
        self.update_return_ui()
        self.log('面板已启动。编辑地图和点位不会发送运动命令。')

    def button(self,text,slot,layout,primary=False):
        b=W.QPushButton(text);b.clicked.connect(slot)
        if primary:b.setProperty('primary',True)
        layout.addWidget(b);return b

    def build_header(self, outer):
        mast=W.QFrame();mast.setObjectName('mast');outer.addWidget(mast)
        header=W.QHBoxLayout(mast);header.setContentsMargins(18,8,14,8);header.setSpacing(12)
        mark=ui.icon_label('arm','#ffffff',30);mark.setObjectName('mark')
        mark.setFixedSize(46,46);mark.setAlignment(QtCore.Qt.AlignCenter);header.addWidget(mark)
        brand=W.QVBoxLayout();brand.setSpacing(0);header.addLayout(brand,3)
        title=W.QLabel('充电机器人工作台');title.setObjectName('identity');brand.addWidget(title)
        self.state=W.QLabel('等待设备状态');self.state.setObjectName('phase')
        self.state.setWordWrap(True);brand.addWidget(self.state)
        self.readings=[]
        for caption,stretch in (('雷达',1),('里程计',1),('定位',1),('底盘供电',1),('48V 接口 · 未校验',2)):
            value=ui.Reading(caption)
            header.addWidget(value,stretch)
            self.readings.append(value)
        self.power_label=W.QLabel(power_text({}));self.power_label.setWordWrap(True)
        self.power_label.setToolTip('只读 /PowerVoltage 与 /PowerVoltage48V，两路分别显示，互不替代。48V 接口报文未校验 CRC、地址和功能码，寄存器含义待厂家确认。超过 3 秒标为过期。不换算电量百分比。')
        self.sensors=W.QLabel('雷达 —   里程计 —   定位 —');self.sensors.setWordWrap(True)
        self.emergency_button=W.QPushButton('■  停止底盘');self.emergency_button.setObjectName('stopBase')
        self.emergency_button.setMinimumSize(240,64)
        self.emergency_button.setToolTip('仅停止底盘，不控制机械臂。')
        self.emergency_button.clicked.connect(self.emergency_stop);header.addWidget(self.emergency_button)
        strip=W.QFrame();strip.setObjectName('strip');outer.addWidget(strip)
        stoprow=W.QHBoxLayout(strip);stoprow.setContentsMargins(18,5,14,5);stoprow.setSpacing(9)
        strip.setMinimumHeight(43)
        stoprow.addWidget(ui.icon_label('plug','#26559a'))
        self.base_note=W.QLabel();self.base_note.setObjectName('baseNote')
        self.stop_note=W.QLabel();self.stop_note.setObjectName('stopNote')
        for label in (self.base_note,self.stop_note):
            label.setWordWrap(True);label.setTextFormat(QtCore.Qt.PlainText)
        stoprow.addWidget(self.base_note,5)
        self.stop_note.setAlignment(QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter)
        stoprow.addWidget(self.stop_note,4)
        self.release_stop_button=self.button('解除停车锁定',self.release_stop,stoprow)
        self.release_stop_button.setProperty('role','warn');self.release_stop_button.setEnabled(False)

    def update_readouts(self):
        s=self.latest
        scan,odom,pose,*power=self.readings
        online=s.get('scan_age',math.inf)<=1
        scan.show_value('{:.1f} Hz'.format(s['scan_hz']) if online else '—', 'live' if online else '')
        for display,key in ((odom,'odom_age'),(pose,'pose_age')):
            fresh=s.get(key,math.inf)<=1
            display.show_value('有数据' if fresh else '等待','live' if fresh else '')
        for display,key in zip(power,('power','power48')):
            data=s.get(key,{});status=data.get('status')
            if status=='fresh' and data.get('voltage') is not None:
                display.show_value('{:.2f} V'.format(data['voltage']))
            elif status in ('stale','invalid'):
                display.show_value('已过期' if status=='stale' else '无效','warn')
            else:
                display.show_value('—')
            display.setToolTip(self.power_label.text()+'\n'+self.power_label.toolTip())

    def module(self,host,title,icon,model):
        group=W.QFrame();group.setObjectName('pane');host.addWidget(group,1)
        column=W.QVBoxLayout(group);column.setContentsMargins(1,1,1,4);column.setSpacing(0)
        head=W.QFrame();head.setObjectName('sectionHead');column.addWidget(head)
        row=W.QHBoxLayout(head);row.setContentsMargins(14,8,14,9);row.setSpacing(9)
        row.addWidget(ui.icon_label(icon,'#263d57',20))
        name=W.QLabel(title);name.setObjectName('sectionTitle');row.addWidget(name,1)
        device=W.QLabel(model);device.setObjectName('model');row.addWidget(device)
        area=W.QScrollArea();area.setObjectName('panelScroll');area.setWidgetResizable(True)
        area.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        column.addWidget(area)
        content=W.QWidget();area.setWidget(content)
        self.module_sections.append(content)
        layout=W.QVBoxLayout(content);layout.setContentsMargins(13,11,13,8);layout.setSpacing(7)
        return layout

    def build_ui(self):
        self.setStyleSheet(ui.STYLE)
        central=W.QWidget();central.setObjectName('desk');self.setCentralWidget(central)
        outer=W.QVBoxLayout(central);outer.setContentsMargins(0,0,0,0);outer.setSpacing(0)
        self.build_header(outer)
        workspace=W.QHBoxLayout();outer.addLayout(workspace,1)
        workspace.setContentsMargins(12,12,12,12);workspace.setSpacing(12)
        self.workspace_layout=workspace
        left=W.QWidget();left.setMinimumWidth(323);left.setMaximumWidth(386);workspace.addWidget(left,4)
        center=W.QFrame();center.setObjectName('pane');workspace.addWidget(center,10)
        right=W.QWidget();right.setMinimumWidth(328);right.setMaximumWidth(405);workspace.addWidget(right,4)
        side=W.QVBoxLayout(right);side.setContentsMargins(0,0,0,0);side.setSpacing(12)
        self.module_sections=[]
        left_column=W.QVBoxLayout(left);left_column.setContentsMargins(0,0,0,0)
        mapside=self.module(left_column,'底盘与场地','base','YCHD')
        navside=self.module(side,'定位与导航','nav','NAV2')
        armside=self.module(side,'机械臂','arm','NOVA 2')
        side.setStretch(0,55);side.setStretch(1,45)
        dl=W.QHBoxLayout();mapside.addLayout(dl)
        self.connect_button=self.button('连接底盘与雷达',self.start_devices,dl,True)
        self.disconnect_button=self.button('断开设备',self.stop_devices,dl)
        mapbox=W.QGroupBox('地图文件');mapside.addWidget(mapbox);ml=W.QVBoxLayout(mapbox)
        self.map_combo=W.QComboBox();self.map_combo.setSizeAdjustPolicy(W.QComboBox.AdjustToMinimumContentsLengthWithIcon);ml.addWidget(self.map_combo)
        row=W.QHBoxLayout();ml.addLayout(row)
        self.button('加载地图',self.load_selected,row);self.button('导入地图…',self.import_map,row)
        self.mapping_tools=W.QWidget();mapping_layout=W.QVBoxLayout(self.mapping_tools);mapping_layout.setContentsMargins(0,0,0,0)
        self.mapping_toggle=ui.disclosure('重新建图',self.mapping_tools);ml.addWidget(self.mapping_toggle)
        ml.addWidget(self.mapping_tools)
        self.map_name=W.QLineEdit(time.strftime('charging_%Y%m%d_%H%M%S'));self.map_name.setPlaceholderText('新地图名称');mapping_layout.addWidget(self.map_name)
        row=W.QHBoxLayout();mapping_layout.addLayout(row)
        self.mapping_button=self.button('开始重新建图',lambda:self.start_backend('mapping'),row,True)
        self.save_map_button=self.button('保存当前地图',self.save_map,row)
        self.nav_button=W.QPushButton('启动定位与导航');self.nav_button.clicked.connect(lambda:self.start_backend('navigation'))
        self.stop_button=W.QPushButton('停止定位 / 建图');self.stop_button.clicked.connect(self.stop_backend)
        self.recovery_button=W.QPushButton('关闭定位 / 建图服务');self.recovery_button.clicked.connect(lambda:self.cleanup_services())
        self.recovery_button.setToolTip('关闭本次或上次面板遗留的建图、Nav2 服务；保留底盘和雷达')
        self.map_label=W.QLabel('尚未加载地图');self.map_label.setWordWrap(True);ml.addWidget(self.map_label)
        stations=W.QGroupBox('充电点');mapside.addWidget(stations);sl=W.QVBoxLayout(stations)
        self.list=W.QListWidget();self.list.setFixedHeight(91);self.list.setItemDelegate(ui.StationDelegate(self.list));self.list.setMouseTracking(True);self.list.currentRowChanged.connect(self.select_station);sl.addWidget(self.list)
        row=W.QHBoxLayout();sl.addLayout(row)
        self.button('新增',self.add_station,row);self.button('删除',self.delete_station,row)
        self.save_points_button=self.button('保存点位',self.save_stations,row)
        self.save_points_button.setProperty('role','soft')
        row=W.QHBoxLayout();sl.addLayout(row)
        self.button('地图点选新增',lambda:self.tool('new_station'),row)
        self.button('按当前位置新增',lambda:self.capture_pose(new=True),row)
        self.station_editor=W.QWidget()
        self.station_details=ui.disclosure('点位参数与标记',self.station_editor);sl.addWidget(self.station_details)
        sl.addWidget(self.station_editor)
        sl=W.QVBoxLayout(self.station_editor);sl.setContentsMargins(0,0,0,0)
        self.station_editor.setEnabled(False)
        self.name=W.QLineEdit();self.name.setPlaceholderText('充电点名称');sl.addWidget(self.name)
        self.socket_valid=W.QCheckBox('已设置充电口标记');sl.addWidget(self.socket_valid)
        row=W.QHBoxLayout();sl.addLayout(row);self.sx=self.number(row,'X');self.sy=self.number(row,'Y')
        self.dock_valid=W.QCheckBox('已设置底盘预停靠位');sl.addWidget(self.dock_valid)
        row=W.QHBoxLayout();sl.addLayout(row);self.dx=self.number(row,'X');self.dy=self.number(row,'Y')
        row=W.QHBoxLayout();sl.addLayout(row);self.yaw=self.number(row,'朝向°',-180,180)
        self.button('应用数值 / 名称',self.apply_fields,sl)
        self.name.textEdited.connect(self.mark_form)
        for field in (self.sx,self.sy,self.dx,self.dy,self.yaw):field.valueChanged.connect(self.mark_form)
        self.socket_valid.toggled.connect(self.mark_form);self.dock_valid.toggled.connect(self.mark_form)
        row=W.QHBoxLayout();sl.addLayout(row)
        self.button('地图标充电口',lambda:self.tool('socket'),row)
        self.button('拖出预停靠朝向',lambda:self.tool('dock'),row)
        self.button('记录当前底盘位置为预停靠位',self.capture_pose,sl)
        self.point_note=W.QLabel('仅编辑充电点，不改变车辆初始位置。');self.point_note.setWordWrap(True);sl.addWidget(self.point_note)
        nl=navside;nl.setSpacing(4)
        self.nav_help=W.QLabel();self.nav_help.setWordWrap(True);nl.addWidget(self.nav_help);self.nav_help.hide()
        row=W.QHBoxLayout();nl.addLayout(row)
        self.nav_button.setProperty('role','soft')
        row.addWidget(self.nav_button);row.addWidget(self.stop_button)
        row=W.QHBoxLayout();nl.addLayout(row)
        self.build_assist(row)
        self.assist_button.setProperty('primary',False);self.assist_button.setProperty('role','soft')
        self.initial_button=self.button('手动标记',lambda:self.tool('initial'),row)
        self.apply_initial_button=self.button('手动应用',self.apply_initial_pose,row)
        self.initial_note=W.QLabel('尚未设置起点');self.initial_note.setWordWrap(True);nl.addWidget(self.initial_note)
        nl.addWidget(ui.line())
        row=W.QHBoxLayout();nl.addLayout(row)
        self.goal_button=self.button('设置导航目标',lambda:self.tool('goal'),row)
        self.cancel_button=self.button('停止去程',self.cancel_navigation,row)
        row=W.QHBoxLayout();nl.addLayout(row)
        self.free_go_button=self.button('去程：地图目标',self.navigate_free,row)
        self.go_button=self.button('去程：充电点',self.navigate,row,True)
        self.go_status=W.QLabel();self.go_status.setWordWrap(True);nl.addWidget(self.go_status);self.go_status.hide()
        self.record_route=W.QCheckBox('自动记录去程');self.record_route.setChecked(True);self.record_route.hide()
        self.route_note=W.QLabel('尚无去程记录');self.route_note.setWordWrap(True);nl.addWidget(self.route_note)
        row=W.QHBoxLayout();nl.addLayout(row)
        self.return_button=self.button('开始返程',self.request_recorded_return,row);self.return_button.setEnabled(False)
        self.return_button.setProperty('role','soft');ui.decorate(self.return_button,'return','#1b4da9')
        self.import_return_button=W.QPushButton('不导入旧轨迹');self.import_return_button.setEnabled(False);self.import_return_button.hide()
        self.return_run_session=None;self.return_hold=CompactReturnPad(self)
        self.return_hold.layout().setContentsMargins(0,0,0,0)
        self.return_hold.start_requested.connect(self.start_return);self.return_hold.cancel_requested.connect(self.stop_return)
        self.return_hold.setEnabled(False);nl.addWidget(self.return_hold);self.return_hold.hide()
        self.return_stop=self.button('停止返程',self.stop_return,row)
        self.return_note=W.QLabel('未准备返程');self.return_note.setWordWrap(True);nl.addWidget(self.return_note)
        self.return_short=W.QCheckBox('短测（3 秒 / 0.15 米）');self.return_short.setChecked(True);nl.addWidget(self.return_short);self.return_short.hide()
        self.nav_label=W.QLabel('尚无导航任务');self.nav_label.setWordWrap(True);nl.addWidget(self.nav_label);self.nav_label.hide()
        extra=W.QWidget();el=W.QVBoxLayout(extra);el.setContentsMargins(0,0,0,0)
        more=ui.disclosure('导航服务操作',extra);nl.addWidget(more);nl.addWidget(extra)
        self.pause_nav_button=self.button('暂停导航计算',self.pause_navigation_compute,el)
        el.addWidget(self.recovery_button)
        self.build_arm_tools_ui(armside)
        self.build_view(center)
        manual_box=W.QGroupBox('键盘操控');ml=W.QVBoxLayout(manual_box)
        for box in (manual_box,mapbox,stations):box.layout().setContentsMargins(0,4,0,0)
        manual_row=W.QHBoxLayout();ml.addLayout(manual_row)
        self.speed_combo=W.QComboBox()
        for speed in SPEEDS_M_S:self.speed_combo.addItem('{:.2f} m/s'.format(speed),speed)
        self.speed_combo.setAccessibleName('键盘速度');manual_row.addWidget(self.speed_combo)
        self.manual_button=self.button('键盘控制',self.enable_keyboard,manual_row)
        self.button('停车并退出',lambda:self.keyboard.disarm('用户停车'),manual_row)
        self.keyboard=KeyboardPad();self.keyboard.released.connect(self.keyboard_released);ml.addWidget(self.keyboard)
        self.steering_note=W.QLabel('键盘意图 / 里程计反馈：等待数据');self.steering_note.setWordWrap(True);ml.addWidget(self.steering_note)
        mapside.addWidget(manual_box)
        for label in (self.initial_note,self.map_label,self.steering_note,self.point_note,self.return_note,self.route_note):
            label.setProperty('role','detail')
        for button in (self.cancel_button,self.return_stop):button.setProperty('role','cancel')
        for column in (mapside,navside,armside):column.addStretch()
        self.arrange()

    def build_view(self, center):
        rl=W.QVBoxLayout(center);rl.setContentsMargins(1,1,1,1);rl.setSpacing(0)
        head=W.QFrame();head.setObjectName('sectionHead');rl.addWidget(head)
        row=W.QHBoxLayout(head);row.setContentsMargins(9,3,11,0);row.setSpacing(4)
        saved=self.button('地图 / 点位',lambda:self.set_view('saved'),row)
        live=self.button('实时建图',lambda:self.set_view('live'),row)
        self.camera_button=W.QPushButton('相机');self.camera_button.setObjectName('camera')
        self.camera_button.setCheckable(True)
        self.camera_button.setToolTip('显示 ICP 和 V3 的实时画面与充电口坐标轴，不单独打开相机')
        row.addWidget(self.camera_button);row.addStretch()
        self.page_buttons={'saved':(saved,'map'),'live':(live,'scan'),'camera':(self.camera_button,'camera')}
        for button,icon in self.page_buttons.values():
            button.setProperty('role','tab')
        self.selected_station=W.QLabel();self.selected_station.setObjectName('selectedStation')
        self.selected_station.setTextFormat(QtCore.Qt.PlainText);row.addWidget(self.selected_station)
        self.log_toggle=W.QPushButton('日志');self.log_toggle.setCheckable(True)
        self.log_toggle.setProperty('role','tool');ui.decorate(self.log_toggle,'log');row.addWidget(self.log_toggle)
        self.log_toggle.setToolTip('查看运行记录与传感器读数')
        self.nav_failure_note=W.QLabel();self.nav_failure_note.setWordWrap(True)
        self.nav_failure_note.setProperty('role','alert')
        rl.addWidget(self.nav_failure_note);self.nav_failure_note.hide()
        self.views=W.QStackedWidget();rl.addWidget(self.views,1)
        map_page=W.QWidget();self.views.addWidget(map_page)
        self.camera_page=CameraPage(self.offline);self.views.addWidget(self.camera_page)
        self.camera_button.toggled.connect(self.views.setCurrentIndex)
        self.camera_test=None
        map_layout=W.QVBoxLayout(map_page);map_layout.setContentsMargins(0,0,0,0);map_layout.setSpacing(0)
        tools=W.QHBoxLayout();tools.setContentsMargins(14,5,9,5);map_layout.addLayout(tools)
        self.hint=W.QLabel('中键拖动 · 滚轮缩放 · 右键取消');self.hint.setWordWrap(True)
        self.hint.setProperty('role','detail');tools.addWidget(self.hint,1)
        cancel=self.button('平移 / 取消',lambda:self.tool(None),tools)
        fit=self.button('适应地图',lambda:self.canvas.fit_map(),tools)
        for button,icon in ((cancel,'drag'),(fit,'fit')):
            button.setProperty('role','tool');ui.decorate(button,icon)
        cancel.setToolTip('切回平移并取消绘制，保留已保存点位')
        self.canvas=MapCanvas();self.canvas.setMinimumSize(400,180);map_layout.addWidget(self.canvas,1)
        self.wall_note=W.QLabel();self.wall_note.setWordWrap(True)
        self.wall_note.setProperty('role','alert');self.wall_note.hide();map_layout.addWidget(self.wall_note)
        footer=W.QHBoxLayout();footer.setContentsMargins(14,6,14,6);footer.setSpacing(2)
        self.map_footer=footer
        map_layout.addLayout(footer)
        legend=W.QHBoxLayout();legend.setSpacing(12);footer.addLayout(legend)
        for color,text in (('#13784d','底盘'),('#2059c6','预停靠'),('#7844b7','充电口'),('#b37303','初始位姿')):
            key=W.QLabel(f'<span style="color:{color}">●</span>&nbsp; {text}')
            key.setProperty('role','detail');legend.addWidget(key)
        legend.addStretch()
        self.cursor_position=W.QLabel('X  —    Y  —  m');self.cursor_position.setProperty('role','detail')
        self.cursor_position.setAlignment(QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter)
        footer.addWidget(self.cursor_position)
        self.views.currentChanged.connect(self.repaint_map)
        self.canvas.poseDrawn.connect(self.pose_drawn)
        self.canvas.operationCanceled.connect(self.cancel_map_operation)
        self.canvas.cursorWorld.connect(self.show_cursor)
        rl.addWidget(ui.line())
        self.build_arm_status_ui(rl)
        rl.addWidget(ui.line())
        bottom=W.QHBoxLayout();rl.addLayout(bottom);bottom.setContentsMargins(14,8,14,8)
        bottom.addWidget(ui.icon_label('cross','#465d77',16))
        self.pose_label=W.QLabel('底盘位姿 · 等待定位');self.pose_label.setWordWrap(True)
        self.pose_label.setObjectName('position');bottom.addWidget(self.pose_label,1)
        details=W.QWidget();rl.addWidget(details)
        log=W.QVBoxLayout(details);log.setContentsMargins(12,0,12,8);log.setSpacing(4)
        self.logview=W.QPlainTextEdit();self.logview.setObjectName('events')
        self.logview.setReadOnly(True);self.logview.setMaximumBlockCount(700);self.logview.setFixedHeight(93)
        log.addWidget(self.logview)
        self.log_path=W.QLabel('日志：'+str(self.logdir));self.log_path.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.log_path.setWordWrap(True)
        for label in (self.sensors,self.power_label,self.log_path):
            label.setProperty('role','detail');label.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Preferred)
            log.addWidget(label)
        details.hide();self.log_toggle.toggled.connect(details.setVisible)
        self.update_page_tabs()

    def show_cursor(self,x,y):
        self.cursor_position.setText('X  {:.3f}    Y  {:.3f}  m'.format(x,y))

    def update_page_tabs(self):
        current='camera' if self.camera_button.isChecked() else self.view_mode
        if current==getattr(self,'selected_page',None):return
        self.selected_page=current
        for page,(button,icon) in self.page_buttons.items():
            active=page==current
            ui.tag(button,'active' if active else '')
            ui.decorate(button,icon,'#1a53b8' if active else '#58687a',17)

    def follow_test_camera(self):
        # A manual switch back to the map stays in effect for this invocation.
        if self.arm_action=='test' and self.arm_process and self.arm_process.state():
            if self.camera_test!=self.arm_invocation:
                self.camera_test=self.arm_invocation
                self.camera_button.setChecked(True)
        elif self.camera_test:
            self.camera_test=None
            self.camera_button.setChecked(False)

    def resizeEvent(self,event):
        super().resizeEvent(event)
        self.arrange()

    def arrange(self):
        compact=self.height()<900
        narrow=self.width()<1250
        if (compact,narrow)==getattr(self,'density',None):return
        self.density=(compact,narrow)
        gap=6 if narrow or compact else 12
        self.workspace_layout.setContentsMargins(gap,gap,gap,gap)
        self.workspace_layout.setSpacing(gap)
        if self.list.currentItem():self.list.scrollToItem(self.list.currentItem())
        self.keyboard.setMinimumHeight(34 if compact else 48)
        self.map_footer.setDirection(W.QBoxLayout.TopToBottom if narrow else W.QBoxLayout.LeftToRight)
        if narrow:self.selected_station.hide()
        else:self.selected_station.show()
        for section in self.module_sections:
            section.setStyleSheet('QPushButton {font-size:13px;min-height:20px;padding:2px 4px;} QGroupBox {padding-top:21px;} QGroupBox::title {padding-top:4px;}' if compact or narrow else '')
            inset=8 if narrow or compact else 13
            section.layout().setContentsMargins(inset,gap,inset,5)
            for layout in section.findChildren(W.QVBoxLayout):layout.setSpacing((2 if narrow else 4) if compact else 8)
            for layout in section.findChildren(W.QHBoxLayout):layout.setSpacing(4 if narrow else 7)

    def number(self,layout,label,minimum=-10000,maximum=10000):
        layout.addWidget(W.QLabel(label));n=W.QDoubleSpinBox();n.setRange(minimum,maximum);n.setDecimals(3);n.setSingleStep(.05);layout.addWidget(n);return n
    def log(self,text,**fields):
        self.logview.appendPlainText(time.strftime('%H:%M:%S')+'  '+text)
        self.events.write(json.dumps({'time':time.time(),'monotonic_s':time.monotonic(),'text':text,**fields},ensure_ascii=False)+'\n');self.events.flush()
    def error(self,text):self.log(text);W.QMessageBox.warning(self,'操作未完成',text)
    def confirm(self,text):return W.QMessageBox.question(self,'请确认',text,W.QMessageBox.Yes|W.QMessageBox.No,W.QMessageBox.No)==W.QMessageBox.Yes
    def refresh_maps(self):
        self.map_combo.clear()
        for path in sorted((ROOT/'maps').glob('*.yaml'),reverse=True):self.map_combo.addItem(path.stem,str(path))
        if self.document:self.map_combo.setCurrentIndex(self.map_combo.findData(self.document.yaml_path))
    def mark_form(self,*args):
        if not self.loading_fields and self.editing_index>=0:self.form_dirty=True
    def dirty_guard(self):
        if self.form_dirty and not self.apply_fields():return False
        if not self.stations or not self.stations.dirty:return True
        answer=W.QMessageBox.question(self,'点位尚未保存','先保存当前点位修改？',W.QMessageBox.Save|W.QMessageBox.Discard|W.QMessageBox.Cancel,W.QMessageBox.Save)
        if answer==W.QMessageBox.Cancel:return False
        return self.save_stations() if answer==W.QMessageBox.Save else True
    def load_selected(self):
        path=self.map_combo.currentData()
        if path:self.load_map(path)
    def import_map(self):
        path,_=W.QFileDialog.getOpenFileName(self,'导入已有地图副本',str(ROOT/'maps'),'地图 (*.yaml *.yml)')
        if path:
            try:copied=import_map_copy(path,ROOT/'maps')
            except (OSError,ValueError,KeyError) as error:self.error(str(error));return
            self.refresh_maps();self.load_map(copied)
    def load_map(self,path,after_save=False):
        if self.document:self.map_combo.setCurrentIndex(self.map_combo.findData(self.document.yaml_path))
        if not self.dirty_guard():return False
        try:doc=MapDocument.load(path);stations=Stations(doc)
        except (OSError,ValueError,KeyError) as error:self.error(str(error));return False
        self.clear_assist()
        self.document=doc;self.stations=stations;self.target=None;self.free_goal=None;self.canvas.tool(None)
        selected=self.map_combo.findData(doc.yaml_path)
        if selected>=0:self.map_combo.setCurrentIndex(selected)
        if not after_save:
            self.view_mode='saved';self.camera_button.setChecked(False)
        self.update_page_tabs()
        if self.view_mode=='saved':self.canvas.set_document(doc)
        # A row number can silently point to a different dock after editing the map.
        saved=self.panel_prefs
        same_map=saved.get('last_map')==doc.yaml_path and saved.get('map_sha256')==doc.fingerprint
        previous=saved.get('station') if same_map else None
        index=stations.points.index(previous) if previous in stations.points else -1
        if len(stations.points)==1 and previous is None:index=0
        self.refresh_station_list(index)
        self.map_label.setText('{}\n{} × {} 格 · {:.3f} m/格'.format(Path(path).name,doc.width,doc.height,doc.resolution))
        if self.initial_map!=(doc.yaml_path,doc.fingerprint):
            self.initial_pose=None;self.initial_map=None
            try:
                saved=self.start_store().read(doc.fingerprint)
                if saved:
                    self.initial_pose=tuple(saved['pose']);self.initial_map=(doc.yaml_path,doc.fingerprint)
                    self.log('已恢复保存的起点参考；尚未应用定位，请核实现车位置',pose_m_rad=self.initial_pose)
            except (OSError,ValueError,KeyError) as error:self.log('无法恢复起点参考：'+str(error))
        # The station selection may have painted the previous map's start pose.
        self.repaint_map()
        self.update_navigation_ui()
        self.log('已加载地图 '+str(path),map_sha256=doc.fingerprint)
        return True
    def editing(self):
        if not self.stations:self.error('请先加载一张已保存的地图。');return False
        if self.view_mode!='saved':self.set_view('saved')
        return True
    def navigation_map_matches(self):
        return bool(self.mode=='navigation' and self.document and
                    self.document.yaml_path==self.active_map and
                    self.document.fingerprint==self.active_fingerprint)
    def set_view(self,view):
        self.clear_assist()
        back_to_map=self.camera_button.isChecked() and view=='saved'
        self.camera_button.setChecked(False)
        doc=self.live_document if view=='live' else self.document
        if back_to_map and doc is None:return
        if doc is None:self.error('尚无实时建图画面。' if view=='live' else '请先加载已保存地图。');return
        self.view_mode=view;self.canvas.tool(None);self.canvas.set_document(doc)
        self.hint.setText('实时建图显示' if view=='live' else '已载入地图与点位编辑（不改变导航正在使用的地图）')
        self.repaint_map()
    def refresh_station_list(self,index=0):
        self.list.blockSignals(True);self.list.clear()
        if self.stations:
            for p in self.stations.points:self.list.addItem(p['name'])
        self.list.blockSignals(False)
        if self.list.count() and index>=0:self.list.setCurrentRow(min(index,self.list.count()-1))
        else:self.select_station(-1)
    def show_station(self):
        i=self.list.currentRow()
        point=self.stations.points[i] if i>=0 else None
        name=point['name'] if point else '请选点'
        self.selected_station.setText('选中  '+self.selected_station.fontMetrics().elidedText(name,QtCore.Qt.ElideMiddle,100) if point else '')
        self.selected_station.setToolTip(name if point else '')
        self.go_button.setText('去程：'+self.go_button.fontMetrics().elidedText(name,QtCore.Qt.ElideMiddle,82).replace('&','&&'))
        self.update_navigation_ui(refresh_tools=False)
        if self.stations.dirty:return
        self.panel_prefs=dict(last_map=self.document.yaml_path,map_sha256=self.document.fingerprint,station=point)
        try:write_json(ROOT/'config'/'panel.json',self.panel_prefs)
        except OSError as error:self.log('无法保存所选充电点：'+str(error))
    def select_station(self,index):
        if self.form_dirty and self.editing_index >= 0:
            if not self.apply_fields():
                self.list.blockSignals(True);self.list.setCurrentRow(self.editing_index);self.list.blockSignals(False)
                return
            self.list.blockSignals(True);self.list.setCurrentRow(index);self.list.blockSignals(False)
        self.loading_fields=True;self.editing_index=index
        self.station_editor.setEnabled(index>=0)
        self.canvas.tool(None)
        p=self.stations.points[index] if self.stations and index>=0 else {'name':'','socket':None,'pre_dock':None}
        self.name.setText(p['name']);self.socket_valid.setChecked(p['socket'] is not None);self.dock_valid.setChecked(p['pre_dock'] is not None)
        for obj,x,y in [(p['socket'],self.sx,self.sy),(p['pre_dock'],self.dx,self.dy)]:
            x.setValue(obj['x_m'] if obj else 0);y.setValue(obj['y_m'] if obj else 0)
        self.yaw.setValue(math.degrees(p['pre_dock']['yaw_rad']) if p['pre_dock'] else 0)
        self.loading_fields=False;self.form_dirty=False
        self.show_station()
        self.repaint_map()
    def add_station(self):
        if not self.editing():return
        if self.form_dirty and not self.apply_fields():return
        name,ok=W.QInputDialog.getText(self,'新增充电点','名称',text='充电位{:02d}'.format(len(self.stations.points)+1))
        if ok:
            try:index=self.stations.add(name)
            except ValueError as error:self.error(str(error));return
            self.refresh_station_list(index)
    def delete_station(self):
        if not self.editing():return
        i=self.list.currentRow()
        if i>=0 and self.confirm('删除充电点“{}”？'.format(self.stations.points[i]['name'])):
            self.form_dirty=False;self.stations.delete(i);self.refresh_station_list(max(0,i-1))
    def apply_fields(self):
        if not self.editing():return False
        i=self.editing_index
        if i<0:self.error('请先新增或选择充电点。');return False
        socket={'x_m':self.sx.value(),'y_m':self.sy.value()} if self.socket_valid.isChecked() else None
        dock={'x_m':self.dx.value(),'y_m':self.dy.value(),'yaw_rad':math.radians(self.yaw.value())} if self.dock_valid.isChecked() else None
        try:self.stations.update(i,self.name.text(),socket,dock)
        except ValueError as error:self.error(str(error));return False
        self.form_dirty=False
        self.list.item(i).setText(self.stations.points[i]['name'])
        self.show_station()
        self.repaint_map();return True
    def save_stations(self):
        if not self.stations:return False
        if self.form_dirty and not self.apply_fields():return False
        try:self.stations.save()
        except OSError as error:self.error(str(error));return False
        self.show_station()
        self.log('点位已保存 '+str(self.stations.path));return True
    def tool(self,mode):
        self.clear_assist()
        self.camera_button.setChecked(False)
        if mode in ('socket','dock'):
            if not self.editing():return
            if self.list.currentRow()<0:self.error('请先选择充电点。');return
        if mode in ('initial','goal','new_station') and not self.document:self.error('请先加载地图。');return
        if mode=='initial' and self.latest.get('busy'):self.error('请先取消导航再重设定位。');return
        if mode in ('initial','goal','new_station'):self.set_view('saved')
        self.canvas.tool(mode)
        self.hint.setText({'socket':'点击充电口位置。','dock':'按住预停靠位置，向车头方向拖动后松开。',
            'new_station':'点击新增底盘停靠点（默认朝向地图 +X）；拖动可指定车头朝向，创建后可修改并保存。',
            'goal':'在目标位置按住，拖出到达朝向，再点击“去程：地图目标”。',
            'initial':'在已保存的地图上按底盘 base_footprint 标位置，拖出车头朝向，核对黄色车体轮廓。',None:'中键拖图 · 滚轮缩放 · 右键取消当前标点。'}[mode])
    def cancel_map_operation(self):
        self.tool(None);self.hint.setText('已取消当前标点；已保存点位保持不变。中键可拖动地图。')

    def pose_drawn(self,mode,x,y,yaw):
        if mode=='assist':
            self.fit_assist((x,y,yaw));return
        if mode=='new_station':
            if not self.editing():return
            if self.form_dirty and not self.apply_fields():return
            number=len(self.stations.points)+1
            names={point['name'] for point in self.stations.points}
            while '充电位{:02d}'.format(number) in names:number+=1
            name='充电位{:02d}'.format(number)
            index=self.stations.add(name)
            self.stations.update(index,name,None,{'x_m':x,'y_m':y,'yaw_rad':yaw})
            self.refresh_station_list(index);self.tool(None)
            self.save_stations();return
        if mode=='goal':
            self.free_goal=(x,y,yaw);self.target=self.free_goal;self.tool(None)
            self.update_navigation_ui(refresh_tools=False)
            self.log('已选择导航目标，尚未发送',x_m=x,y_m=y,yaw_rad=yaw);return
        if mode=='initial':
            if self.latest.get('busy'):self.error('请先取消导航再重设定位。');return
            self.initial_pose=(x,y,yaw);self.initial_map=(self.document.yaml_path,self.document.fingerprint)
            self.tool(None);self.update_navigation_ui();self.repaint_map()
            try:self.start_store().write(self.document.fingerprint,self.initial_pose,'manual_reference')
            except (OSError,ValueError) as error:self.error('已标记，但起点参考保存失败：'+str(error));return
            self.log('已保存车辆起点参考，尚未应用定位',pose_m_rad=self.initial_pose);return
        if not self.editing():return
        if mode=='socket':self.socket_valid.setChecked(True);self.sx.setValue(x);self.sy.setValue(y)
        else:self.dock_valid.setChecked(True);self.dx.setValue(x);self.dy.setValue(y);self.yaw.setValue(math.degrees(yaw))
        self.apply_fields();self.tool(None)
    def start_store(self):
        return StartStore(ROOT/'config'/'starts'/(self.document.fingerprint+'.json'))

    def apply_initial_pose(self):
        if self.assist_token is not None:return
        if self.docking_guard():return
        if self.initial_pose is None:self.error('请先在地图上标记车辆位置和车头朝向。');return
        if self.offline or self.stopping_backend or not self.navigation_map_matches():self.error('位置已标记，请先启动本图定位导航。');return
        if not self.latest.get('initial_ready',False):self.error('定位节点尚未准备好接收初始位置，请查看启动状态。');return
        if self.latest.get('busy') or self.keyboard.armed or self.latest.get('manual') or self.latest.get('manual_stop_pending'):
            self.error('请先结束导航或键盘控制，待车辆停稳后应用初始位置。');return
        x,y,yaw=self.initial_pose
        if self.confirm('确认车辆已停稳，实际位置为 X {:.2f} m，Y {:.2f} m，朝向 {:.1f}°？\n只更新定位，不移动车辆。'.format(x,y,math.degrees(yaw))):
            if self.stopping_backend or not self.navigation_map_matches():self.error('定位已停止或地图已切换，未应用初始位置。');return
            try:self.require_arm_idle()
            except (OSError,ValueError) as error:self.error(str(error));return
            self.nav_failure_note.clear();self.nav_failure_note.hide()
            self.bridge.commands.put(('initial',self.initial_pose))
            self.log('已请求应用初始位置，请检查雷达与地图是否重合',pose_m_rad=self.initial_pose)

    def capture_pose(self,new=False):
        if self.assist_token is not None:self.error('请先结束辅助定位，再核实停靠位。');return
        if not self.editing():return
        if not self.navigation_map_matches() or self.latest.get('pose_age',math.inf)>1 or self.latest.get('odom_age',math.inf)>1:
            self.error('需要当前地图的实时定位和里程计。');return
        v,w=self.latest['velocity']
        if abs(v)>.01 or abs(w)>.02 or self.latest['busy']:self.error('请在底盘停稳、导航结束后记录。');return
        if not self.confirm('确认当前定位与实车一致，将当前位置保存为预停靠位？'):return
        self.pose_drawn('new_station' if new or self.list.currentRow()<0 else 'dock',*self.latest['pose'])

    def emergency_stop(self):
        self.clear_assist('已取消辅助定位')
        self.note_base_stop('操作员紧急停车')
        if self.bridge and not self.offline:
            self.bridge.emergency_stop()
            self.keyboard.disarm('停止底盘');self.latest=self.bridge.snapshot()
            self.save_motion_recovery(self.latest.get('motion_recovery_required',False))
            self.log('已请求停止当前底盘任务；不锁定后续操作，旧任务不会自动恢复')
        else:self.stop_note.setText('离线预览：没有连接底盘，未发送停车命令。');return
        self.update_navigation_ui()

    def save_motion_recovery(self,required):
        try:
            write_json(self.motion_recovery_marker,dict(required=bool(required),automatic_resume=False))
            self.saved_motion_recovery=bool(required);return True
        except OSError as error:
            self.log('无法保存底盘恢复状态',error=str(error));return False

    def sync_motion_recovery(self):
        if 'motion_recovery_required' in self.latest and bool(self.latest['motion_recovery_required'])!=self.saved_motion_recovery:
            self.save_motion_recovery(self.latest['motion_recovery_required'])

    def release_stop(self):
        if not self.bridge or self.offline:return
        self.latest=self.bridge.snapshot()
        if not (self.latest.get('software_stop') or self.latest.get('motion_recovery_required')):return
        label,_,prompt=recovery_hint(self.latest,self.control_issue())
        if not prompt or self.assist_token is not None:return
        if self.docking_active:
            self.error('请先在机械臂区确认已收拢并释放底盘。');return
        if not self.confirm(prompt):return
        self.latest=self.bridge.snapshot()
        current,_,message=recovery_hint(self.latest,self.control_issue())
        if (current!=label or (current!='仅恢复面板' and message!=prompt) or self.docking_active or
                not (self.latest.get('software_stop') or self.latest.get('motion_recovery_required'))):
            self.error('底盘状态已变化，未解除保护，请核对最新提示。');return
        if not self.save_motion_recovery(True):
            self.error('恢复状态无法保存，请检查文件权限；未解除底盘运动保护');return
        self.keyboard.disarm('人工恢复面板，不恢复旧按键')
        try:
            result=self.bridge.release_stop(panel_only=label=='仅恢复面板')
        except (OSError,ValueError) as error:self.error(str(error));return
        self.latest=self.bridge.snapshot()
        self.return_run_session=None
        if result and result.get('kind')=='panel_only':
            self.log('面板已恢复；底盘运动未放行',reasons=result['reasons'])
        else:self.log('已请求确认底盘就绪；等待仲裁零速确认，不自动恢复任务')
        self.update_navigation_ui();self.update_return_ui()

    def application_state(self,state):
        if state!=QtCore.Qt.ApplicationActive:self.keyboard.disarm('窗口失去激活')

    def enable_keyboard(self):
        if self.assist_token is not None:return
        if self.docking_guard():return
        if self.offline or not self.bridge or self.latest.get('odom_age',math.inf)>1:
            self.error('请先连接底盘并等待里程计就绪；不需要启动建图或导航。');return
        if self.latest.get('busy'):
            self.error('请先取消导航，等待任务结束和底盘停稳，再开启键盘。');return
        if not self.confirm('开启键盘操控底盘？\n保持机械臂收拢，关闭其他键盘/遥控发送程序。手动控制不自动避障。\nW/S 前进后退，配合 A/D 转向；松键停车。'):return
        try:
            self.require_arm_idle()
            self.bridge.enable_manual()
        except (ValueError,OSError) as error:self.error(str(error));return
        self.keyboard.arm()
        self.log('键盘控制已开启',speed_m_s=self.speed_combo.currentData())

    def keyboard_released(self,reason):
        if self.bridge:self.bridge.disable_manual(reason)
        self.log('键盘控制退出：'+reason)

    def manual_heartbeat(self):
        if self.bridge:
            self.bridge.gui_heartbeat(self.document.fingerprint if self.navigation_map_matches() else None)
            if self.return_run_session:self.bridge.return_keepalive(self.return_run_session)
        # Consume ready worker results without waiting for a full redraw.
        self.refresh_arm_presence()
        if not self.keyboard.armed:return
        if self.arm_tool_busy():
            self.keyboard.disarm('机械臂工具运行中或状态未确认');return
        if self.latest.get('odom_age',math.inf)>1:
            self.keyboard.disarm('底盘反馈已中断');return
        if not self.bridge.update_manual(self.keyboard.keys(),self.speed_combo.currentData()):
            self.keyboard.disarm('控制已停止，请重新开启')

    def device_ports_ready(self):
        for label,path in (('底盘','/dev/ychd_controller'),('雷达','/dev/ychd_lidar')):
            if not Path(path).exists():
                self.error(label+'串口未连接，请检查 '+path);return False
            if not os.access(path,os.R_OK|os.W_OK):
                self.error(label+'串口缺少读写权限，请检查 '+path);return False
        return True

    def start_devices(self):
        if self.docking_guard():return
        if self.cleanup:self.error('正在关闭服务，请等待结束。');return False
        if self.offline:self.error('离线预览不启动硬件。');return False
        if self.disconnecting or time.monotonic()<self.feedback_clear_at:
            self.error('正在断开设备，请等待驱动退出和旧反馈过期。');return False
        if self.base_process:return True
        if not self.graph_ready:self.error('正在读取 ROS 节点状态，请稍后再试。');return False
        occupied=[n for n in self.latest.get('nodes',[]) if n in DEVICE_NODES]
        odom=self.latest.get('odom_age',math.inf)<=1
        scan=self.latest.get('scan_age',math.inf)<=1
        if odom and scan:
            self.log('已收到外部里程计与雷达数据，未重复启动设备。底盘控制状态另行检查。');return True
        if occupied or odom or scan:
            self.error('已有部分设备或反馈，请先核对原驱动窗口，未重复启动。'+', '.join(occupied));return False
        if not self.device_ports_ready():return False
        proc=QtCore.QProcess(self);self.base_process=proc
        proc.setProcessChannelMode(proc.MergedChannels);proc.setWorkingDirectory(str(ROOT))
        proc.readyReadStandardOutput.connect(lambda:self.process_output(proc))
        proc.finished.connect(self.devices_finished);proc.errorOccurred.connect(lambda e:self.process_error(proc,e))
        args=['ros2','launch',str(ROOT/'navigation.launch.py'),'mode:=devices']
        self.connect_button.setEnabled(False)
        proc.start('/usr/bin/setsid',args);self.log('连接底盘与雷达',command=args)
        return True

    def stop_devices(self):
        if self.docking_guard() or (self.disconnecting and time.monotonic()<self.disconnect_retry_at):return
        proc=self.base_process
        if not proc:
            self.error('本面板没有启动设备进程；外部驱动请在原窗口关闭。');return
        if self.latest.get('busy'):
            self.error('请先取消正在执行的导航任务，待底盘停稳后断开。');return
        self.keyboard.disarm('断开设备')
        if not self.confirm('确认底盘已停稳，断开本面板的底盘与雷达连接？\n建图/定位进程不会被关闭，但将失去实时传感器数据。'):return
        if self.base_process is not proc or self.cleanup or self.docking_active or self.latest.get('busy'):
            self.log('设备或任务状态已变化，未发送断开信号。');return
        pid=int(proc.processId())
        if not pid:return
        try:os.killpg(pid,signal.SIGINT)
        except ProcessLookupError:self.log('设备进程已退出，等待面板刷新。');return
        except PermissionError:self.error('无权断开本面板设备进程，请检查进程权限。');return
        self.disconnecting=True;self.disconnect_retry_at=time.monotonic()+8.
        self.disconnect_button.setEnabled(False);self.log('请求断开设备',pid=pid)

    def devices_finished(self,code,status):
        self.base_process=None;self.disconnecting=False;self.keyboard.disarm('设备连接已结束')
        self.feedback_clear_at=time.monotonic()+1.
        self.log('设备进程已退出',exit_code=code)

    def start_backend(self,mode):
        if self.docking_guard():return
        if self.cleanup:self.error('正在关闭服务，请等待结束。');return
        if self.offline:self.error('离线预览不启动硬件。');return
        if self.backend:
            self.error('建图和定位共享 map 坐标系，请先停止当前建图/定位模式再切换。');return
        if not self.graph_ready:self.error('正在读取 ROS 节点状态，请稍后再试。');return
        occupied=[n for n in self.latest.get('nodes',[]) if n in ('slam_gmapping','slam_toolbox','amcl','map_server','controller_server','nav2_container','planner_server','bt_navigator')]
        if occupied:self.error('已有建图/定位服务，请先核对“导航服务操作 → 关闭定位 / 建图服务”。'+', '.join(occupied));return
        if not self.device_ports_ready():return
        if mode=='navigation' and not self.document:self.error('请先加载地图。');return
        label='重新建图' if mode=='mapping' else '定位与导航（'+Path(self.document.yaml_path).name+'）'
        if not self.confirm('启动'+label+'？设备未连接时将自动连接。\n启动本身不会发送导航目标。'):return
        if not self.start_devices():return
        self.backend_failure='';self.stopping_backend=False;self.nav_output_buffer='';self.nav_failure_note.clear();self.nav_failure_note.hide()
        self.bridge.reset_view()
        self.camera_button.setChecked(False)
        self.view_mode='live' if mode=='mapping' else 'saved'
        self.update_page_tabs()
        if mode=='navigation':self.canvas.set_document(self.document)
        else:
            self.live_document=None
            self.canvas.set_document(None)
            self.hint.setText('等待本轮建图的第一张地图…')
        self.active_fingerprint=self.document.fingerprint if mode=='navigation' else None
        self.mode=mode;self.active_map=self.document.yaml_path if mode=='navigation' else None
        self.nav_started_at=time.monotonic() if mode=='navigation' else None
        self.nav_ready_at=None
        self.live_seq=-1;self.latest_map_seen=0;self.target=self.free_goal if mode=='navigation' else None;self.canvas.tool(None)
        args=['ros2','launch',str(ROOT/'navigation.launch.py'),'mode:='+mode]
        if self.active_map:args.extend(('map:='+self.active_map,'map_sha:='+self.active_fingerprint))
        proc=QtCore.QProcess(self);self.backend=proc
        proc.setProcessChannelMode(proc.MergedChannels);proc.setWorkingDirectory(str(ROOT))
        proc.readyReadStandardOutput.connect(lambda:self.process_output(proc))
        proc.finished.connect(self.backend_finished)
        proc.errorOccurred.connect(lambda e:self.process_error(proc,e))
        proc.start('/usr/bin/setsid',args)
        self.update_navigation_ui();self.log('启动模式 '+mode,command=args)
    def process_output(self,proc):
        text=bytes(proc.readAllStandardOutput()).decode(errors='replace')
        self.console.write(text);self.console.flush()
        if proc is self.backend:
            self.nav_output_buffer+=text
            lines=self.nav_output_buffer.split('\n');self.nav_output_buffer=lines.pop()
            for line in lines:
                if 'Starting point in lethal space' in line:
                    self.nav_failure_note.setText('地图上起点车身与障碍重叠，无法规划。请核对初始定位、雷达与地图是否重合及车体尺寸。只改终点无法解决。')
                    self.nav_failure_note.show()
                    self.log('导航规划失败：起点碰撞',raw=line.strip())
                elif 'goal is occupied' in line:
                    self.nav_failure_note.setText('目标位置被占用。请核对目标位置与车头朝向。')
                    self.nav_failure_note.show()
                    self.log('导航规划失败：目标占用',raw=line.strip())
        for line in text.splitlines():
            self.logview.appendPlainText(line)
            if proc is self.backend and ('[ERROR]' in line or 'exception' in line.lower()):self.backend_failure=line.strip()
    def process_error(self,proc,error):
        if error==QtCore.QProcess.FailedToStart:
            self.error('进程无法启动：'+proc.errorString())
            if proc is self.backend:self.backend_failure=proc.errorString();self.backend=None;self.mode=None
            if proc is self.base_process:self.base_process=None;self.disconnecting=False
            if proc is self.saver:self.saver=None
    def stop_backend(self):
        if self.docking_guard():return
        self.keyboard.disarm('停止底盘模式')
        if not self.backend:return
        if self.saver:self.error('地图仍在保存，请等待保存结果。');return
        if self.latest.get('busy'):self.cancel_navigation();self.error('已请求取消导航；等待结束并确认底盘停稳后，再停止当前模式。');return
        proc=self.backend
        if not self.confirm('停止当前建图/定位进程？\n底盘与雷达保持连接。建图请先保存地图。'):return
        if self.backend is not proc or self.saver or self.cleanup or self.docking_active or self.latest.get('busy'):
            self.log('当前模式或任务状态已变化，未发送停止信号。');return
        pid=int(proc.processId())
        if not pid:return
        try:os.killpg(pid,signal.SIGINT)
        except ProcessLookupError:self.log('建图或定位进程已退出，等待面板刷新。');return
        except PermissionError:self.error('无权停止建图或定位进程，请检查进程权限。');return
        self.stopping_backend=True;self.state.setText('正在停止');self.log('请求停止模式',pid=pid)
    def backend_finished(self,code,status):
        self.log('模式已退出',exit_code=code);self.backend=None;self.mode=None;self.active_map=None
        if self.stopping_backend:self.backend_failure=''
        elif code and not self.backend_failure:self.backend_failure='启动进程退出，返回码 '+str(code)
        self.stopping_backend=False;self.canvas.tool(None)
        self.active_fingerprint=None
        if self.document:self.set_view('saved')
        self.update_navigation_ui()
    def save_map(self):
        if self.mode!='mapping' or not self.backend:self.error('请先启动建图。');return
        if not self.latest_map_seen:self.error('尚未收到本次建图的地图。');return
        if self.latest.get('scan_age',math.inf)>1 or self.latest.get('odom_age',math.inf)>1:
            self.error('雷达或里程计已中断，请恢复后保存地图。');return
        if self.saver:return
        name=self.map_name.text().strip()
        if not name or Path(name).name!=name or name in ('.','..'):self.error('请填写地图名称，不含目录。');return
        prefix=ROOT/'maps'/name
        if Path(str(prefix)+'.yaml').exists() or Path(str(prefix)+'.pgm').exists():
            self.error('地图名称已存在，请换一个新名称，保留旧地图和点位。');return
        self.save_prefix=prefix
        proc=QtCore.QProcess(self);self.saver=proc
        proc.setProcessChannelMode(proc.MergedChannels);proc.readyReadStandardOutput.connect(lambda:self.process_output(proc))
        proc.finished.connect(self.map_saved);proc.errorOccurred.connect(lambda e:self.process_error(proc,e))
        proc.start('ros2',['run','nav2_map_server','map_saver_cli','-f',str(prefix),
                          '--ros-args','-p','save_map_timeout:=10.0'])
        self.log('正在保存地图 '+str(prefix))
    def map_saved(self,code,status):
        self.saver=None
        if code!=0:self.error('地图保存失败，请查看运行日志。');return
        self.refresh_maps()
        if self.load_map(str(self.save_prefix)+'.yaml',after_save=True):
            self.hint.setText('已保存。点“地图 / 点位”标注新图，定位前请先点“停止定位 / 建图”。')
            self.log('地图保存成功；可停止建图。')
        else:
            current=Path(self.document.yaml_path).name if self.document else '无'
            self.error('新图 '+self.save_prefix.name+'.yaml 已写盘，但未切换。当前加载的地图为 '+current+'。')
    def navigate(self):
        if self.form_dirty and not self.apply_fields():return
        i=self.list.currentRow()
        if not self.stations or i<0 or not self.stations.points[i]['pre_dock']:
            self.error('请选择已设置预停靠位的充电点。');return
        p=self.stations.points[i];d=p['pre_dock']
        self.navigate_pose((d['x_m'],d['y_m'],d['yaw_rad']),p['name']+'预停靠位',station=True)

    def navigate_free(self):
        if self.free_goal is None:self.error('请先在地图选择目标位置和到达朝向。');return
        self.navigate_pose(self.free_goal,'地图选定目标')

    def wall_issue(self,pose,state,station=False):
        if not self.document or not rectangles(self.document.fingerprint):return ''
        sha=self.document.fingerprint
        if pose is not None and conflicts(sha,pose):
            return '预停靠位车身压到禁行带，请重标' if station else '地图目标车身压到禁行带，请重选'
        if self.navigation_map_matches():
            if state.get('pose') is None or not state.get('pose_age',math.inf)<=1:
                return '等待定位更新后核对禁行带'
            if conflicts(sha,state['pose']):return '当前车身压到禁行带，请核对定位'
        return ''

    def navigate_pose(self,pose,label,*,station=False):
        if self.assist_token is not None:self.error('请先结束辅助定位。');return
        if self.docking_guard():return
        if self.stopping_backend or self.disconnecting:self.error('定位或设备正在退出，未发送导航目标。');return
        if self.keyboard.armed or self.latest.get('manual') or self.latest.get('manual_stop_pending'):
            self.error('请先退出键盘控制，待底盘停稳后再导航。');return
        if self.offline or not self.navigation_map_matches():
            self.error('请启动定位导航，并选择它正在使用的地图后再发目标。');return
        if self.latest.get('pose_age',math.inf)>1 or self.latest.get('scan_age',math.inf)>1 or self.latest.get('odom_age',math.inf)>1:
            self.error('定位、雷达或里程计尚未就绪，请先设置初始位置并检查显示。');return
        if self.latest.get('busy'):self.error('已有导航任务，请先取消或等待完成。');return
        if self.arm_tool_busy():self.error('机械臂工具仍在运行，请先结束并确认收拢');return
        issue=self.wall_issue(pose,self.latest,station)
        if issue:self.error(issue);return
        note='\n充电点去程只前进，末段减速，停稳后核对偏差，不自动补移。' if station else ''
        if not self.confirm('前往“{}”？\nX {:.2f} m，Y {:.2f} m，朝向 {:.1f}°{}\n确认定位正确、底盘通道畅通、工具已收拢。'.format(label,pose[0],pose[1],math.degrees(pose[2]),note)):return
        if self.stopping_backend or not self.navigation_map_matches():self.error('定位已停止或地图已切换，未发送导航目标。');return
        try:self.require_arm_idle()
        except (OSError,ValueError) as error:self.error(str(error));return
        try:
            current=self.bridge.snapshot()
            issue=self.wall_issue(pose,current,station)
            if issue:self.error(issue);return
            session=RawChassisSession(self.document.fingerprint,self.start_store().path,self.logdir,
                                      current,time.monotonic(),self.bridge.raw_samples_since,
                                      station_target=pose if station else None)
        except (OSError,ValueError,KeyError) as error:
            self.log('raw_record_start_refused',reason=str(error),timing=raw_timing(locals().get('current') or self.latest,time.monotonic()))
            self.error('无法开始实际轨迹记录：'+str(error));return
        try:self.bridge.request_goal(pose,request_id=session.goal_id,station=station)
        except ValueError as error:
            session.stop('导航请求未提交：'+str(error),time.monotonic())
            self.error(str(error));return
        # Commit the new recording only after Bridge accepts the request. A
        # refused button action must not erase a usable completed recording.
        previous=self.chassis_session
        self.chassis_session=session;self.imported_return_plan=None
        if previous:previous.stop('新导航请求，旧记录不自动恢复',time.monotonic())
        self.nav_failure_note.clear();self.nav_failure_note.hide()
        self.target=pose
        self.log('请求前往 '+label,pose_m_rad=pose,map_sha256=self.document.fingerprint)
    def update_route(self):
        if not self.chassis_session:
            self.update_return_ui();return
        session=self.chassis_session
        try:
            sha=self.document.fingerprint if self.navigation_map_matches() else 'map-changed'
            cached_timing=raw_timing(self.latest,time.monotonic())
            # GUI layout/process inspection may outlive a display snapshot.
            # Refresh from the ROS-owned tracker immediately before validation;
            # do not modify source or receive timestamps to make it pass.
            current=self.bridge.snapshot() if self.bridge else self.latest
            checked=time.monotonic();self.latest=current
            arrived=session.update(current,sha,checked,record_candidate=True)
            if (isinstance(cached_timing.get('receive_age_s'),(int,float)) and
                    cached_timing['receive_age_s']>.25 and not getattr(session,'ui_snapshot_refresh_reported',False)):
                session.ui_snapshot_refresh_reported=True
                self.log('raw_recording_refreshed_stale_ui_snapshot',cached=cached_timing,
                         current=raw_timing(current,checked),phase=session.core.phase)
            if arrived:
                if session.parking:
                    self.log(session.parking.summary(),parking=session.parking.report,cycle_id=session.cycle_id)
                if not session.return_eligible:
                    self.log('不能生成纯倒车返程候选：记录已完成，但暂不能返程：'+session.return_qualification['reason'])
            self.route_note.setText(session.status().split('\n')[0]);self.route_note.setToolTip(session.status())
        except (OSError,ValueError,KeyError) as error:
            session.core.stop_or_take_over('记录失败：'+str(error));self.route_note.setText(session.status().split('\n')[0]);self.route_note.setToolTip(session.status())
        issue=getattr(session,'return_rejection',None)
        if issue and not getattr(session,'return_issue_reported',False):
            session.return_issue_reported=True
            self.log('去程继续记录，暂不能返程：'+issue['reason'],return_qualification=issue,
                     recording_continues=True,stop_requested=False)
        if session.core.phase=='blocked' and isinstance(session,RawChassisSession) and not getattr(session,'stop_requested',False):
            session.stop_requested=True
            if self.bridge:self.bridge.emergency_stop(reason='recording_failed',detail=str(session.block_reason))
            self.log('原始去程记录失败，已请求停车：'+str(session.block_reason))
        self.update_return_ui()

    def import_return_route(self):
        self.error('原始里程模式必须同面板、同里程会话重新录去程，不能导入旧地图轨迹。');return
        if self.offline or not self.bridge or not self.document:return
        if self.docking_guard():return
        selected,_=W.QFileDialog.getOpenFileName(self,'选择原去程记录 cycle.json',str(ROOT/'logs'),'去程记录 (cycle.json)')
        if not selected:return
        try:
            source=load_source(Path(selected).parent,self.document.yaml_path)
            old=source['plan']
            if not self.confirm('将原轨迹几何保留，并绑定当前的新会话。\n来源轮次 '+old['cycle_id']+'\n请独立核实：车辆确在原记录停点附近、地标/激光与地图重合、通道清空、机构收拢、人员持续监护，物理断电由现场人员负责。\n不会平移旧路线、不会自动移动；重验后30秒内准备。'):return
            confirmations={key:True for key in ('at_recorded_stop_verified','landmark_alignment_checked',
                'operator_present','route_cleared','arm_stowed','physical_stop_user_managed')}
            self.imported_return_plan=self.bridge.revalidate_saved_route(Path(selected).parent,self.document.yaml_path,confirmations)
            receipt=self.logdir/('revalidated-'+self.imported_return_plan['cycle_id']+'.json')
            write_json(receipt,self.imported_return_plan)
            self.log('旧轨迹已显式重验，尚未执行',source_cycle_id=old['cycle_id'],new_cycle_id=self.imported_return_plan['cycle_id'],receipt=str(receipt))
            self.latest=self.bridge.snapshot();self.update_return_ui()
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.imported_return_plan=None;self.error('旧轨迹重验失败：'+str(error))

    def request_recorded_return(self):
        if self.assist_token is not None:return
        if self.return_run_session:return
        if self.latest.get('return_active'):
            if self.latest.get('return_state',{}).get('phase')=='ready':self.start_return()
            return
        if self.prepare_return():self.start_return()

    def prepare_return(self):
        if self.offline or not self.bridge or (not self.chassis_session and not self.imported_return_plan):return
        if self.docking_guard():return
        try:
            plan=self.imported_return_plan or self.chassis_session.return_candidate()
            if not self.confirm('沿本轮记录返程（{:.2f} m/s）？\n确认通道清空、机械臂和枪头收拢、线缆安全，实体停车可用，其他控制已交接。\n全程现场监护；无后向自动避障。'.format(self.latest.get('arbiter',{}).get('return_speed_m_s',.15))):return False
            self.require_arm_idle()
            confirmations={name:True for name in ('operator_present','route_cleared','physical_stop_ready',
                'arm_stowed','exclusive_control_confirmed','no_rear_detection_acknowledged')}
            self.bridge.prepare_return(plan,self.start_store().path,self.document.yaml_path,
                confirmations,short_test=self.return_short.isChecked())
            self.return_run_session=None
            self.log('返程检查通过，准备提交启动请求')
            self.latest=self.bridge.snapshot();self.update_return_ui();return True
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.error('不能返程：'+str(error));return False

    def start_return(self):
        if self.docking_guard():return
        if not self.bridge:return
        try:
            self.require_arm_idle()
            self.return_run_session=self.bridge.start_return()
            self.log('已请求启动返程；停止、急停或故障后不自动续行')
            self.latest=self.bridge.snapshot();self.update_return_ui()
        except (ValueError,TypeError,OSError) as error:
            self.return_hold.set_running(False);self.error('不能启动返程：'+str(error))

    def stop_return(self):
        self.note_base_stop('操作员停止返程')
        self.return_run_session=None;self.return_hold.set_running(False)
        if self.bridge:self.bridge.stop_return('操作员停止返程')
        self.log('已请求停止返程，不自动恢复')

    def update_return_ui(self):
        state=self.latest.get('return_state',{})
        active=self.latest.get('return_active',False)
        arbiter=self.latest.get('arbiter',{})
        starting=active and state.get('phase')=='ready' and not self.return_run_session
        reasons=return_reasons(self.latest,self.chassis_session,now=time.monotonic(),offline=self.offline,
                               cleanup=bool(self.cleanup),docking=self.docking_active,starting=starting)
        if self.arm_tool_busy() and not self.docking_active:
            reasons.append('机械臂工具运行中或状态未确认')
        eligible=not reasons
        self.return_button.setEnabled(eligible and self.assist_token is None)
        short_only=arbiter.get('release_profile')=='short_only'
        full_trial=arbiter.get('release_profile')=='supervised_trial'
        per_route=arbiter.get('release_profile')=='recorded_route'
        if short_only:self.return_short.setChecked(True)
        if full_trial or per_route:self.return_short.setChecked(False)
        self.return_short.setEnabled(not active and not short_only and not full_trial and not per_route)
        self.import_return_button.setEnabled(False)
        self.return_hold.setEnabled(active and arbiter.get('return_start_mode')=='click')
        if not active:self.return_run_session=None
        self.return_hold.set_running(bool(self.return_run_session))
        self.return_stop.setEnabled(active)
        labels={'idle':'未准备','ready':'已准备，等待点击启动','running':'正在沿实测轨迹倒车',
            'goal_wait_still':'已到记录起点，等待实测停稳','complete':'已回到本轮里程起点并停稳',
            'stopped':'返程已停止，需重新核查'}
        text=labels.get(state.get('phase'),'未准备')
        if state.get('reason'):text+='：'+str(state['reason'])
        if full_trial:text+='\n一次完整试验 · {:.2f} m/s · 单击启动 / 点击停止取消；运行后本次授权不再复用。'.format(arbiter.get('return_speed_m_s',.05))
        if not arbiter.get('commissioned'):text+='\n尚未完成现场验收，实车输出禁用。'
        if self.latest.get('raw_odom_error'):text+='\n原始里程未就绪：'+str(self.latest['raw_odom_error'])
        if per_route:text+='\n按本轮有效去程返程；无全局一次性试验次数限制。'
        if reasons:brief=reasons[0]
        elif starting:brief='已就绪，点击开始返程'
        elif active:brief=labels.get(state.get('phase'),'返程运行中')
        else:brief='本轮去程有效，可开始返程'
        if active and state.get('phase')!='ready':brief=labels.get(state.get('phase'),brief)
        if active and self.return_run_session and state.get('phase')=='ready':brief='正在启动返程'
        if state.get('reason') and not active:brief+='：'+str(state['reason'])
        self.return_note.setText(brief)
        details='\n'.join(reasons) if reasons else text
        self.return_button.setToolTip(details);self.return_note.setToolTip(details+'\n同会话原始里程；人工监护，无后向自动避障。')
        if active:
            for button in (self.manual_button,self.connect_button,self.disconnect_button,self.nav_button,
                self.mapping_button,self.initial_button,self.apply_initial_button,self.go_button,
                self.free_go_button,self.recovery_button,self.stop_button,self.docking_button):button.setEnabled(False)

    def cancel_navigation(self):
        self.note_base_stop('操作员取消导航')
        if self.latest.get('return_active'):self.stop_return();return
        if self.bridge:self.bridge.commands.put(('cancel',()));self.log('请求取消导航；等待服务器确认')

    def update_devices_ui(self):
        s=self.latest
        owned=self.base_process is not None
        odom=s.get('odom_age',math.inf)<=1
        scan=s.get('scan_age',math.inf)<=1
        external=not owned and (odom or scan or any(n in DEVICE_NODES for n in s.get('nodes',())))
        block=''
        if self.offline:block='离线预览，不能连接设备'
        elif self.cleanup:block='正在关闭服务，等待进程退出'
        elif self.docking_active:
            block='机械臂占用底盘 · '+('工具运行中或状态核对中，请等待结束' if self.arm_tool_busy() else
                '现场确认收拢、退枪和线缆安全后，点右侧“机械臂 → 已收拢，释放底盘”')
        elif s.get('return_active'):block='返程已准备或正在执行，连接操作暂不可用'
        elif time.monotonic()<self.feedback_clear_at:block='设备已退出，等待旧反馈过期'
        elif not self.graph_ready:block='正在读取 ROS 设备状态'
        retry=self.disconnecting and time.monotonic()>=self.disconnect_retry_at and not block
        if self.disconnecting and not block:
            block='设备进程仍未退出，请核对日志，可再次点“断开设备”' if retry else '正在断开底盘与雷达，等待驱动退出'
        if block:note=block
        elif owned or external:
            source='本面板驱动' if owned else '外部设备或反馈'
            note=source+' · '+('里程计有数据' if odom else '等待里程计')+' · '+('雷达有数据' if scan else '等待雷达')
            if external:note+='，请在原窗口管理连接'
        else:note='底盘与雷达未连接 · 可点左侧“连接底盘与雷达”'
        self.base_note.setText(note)
        self.connect_button.setEnabled(not block and not owned and not external)
        self.disconnect_button.setEnabled((not block or retry) and owned and not s.get('busy'))
        self.connect_button.setToolTip(note if not self.connect_button.isEnabled() else '连接底盘和雷达，不启动导航。')
        self.disconnect_button.setToolTip(block or ('请先结束底盘任务并确认停稳' if s.get('busy') else
            '断开本面板启动的底盘与雷达，保留建图或定位进程' if owned else '只能断开本面板启动的设备'))
        return block

    def control_issue(self):
        s=self.latest;a=s.get('arbiter',{})
        if not 0<=s.get('arbiter_age',math.inf)<=.25:return '等待底盘控制反馈'
        if not a.get('commissioned'):return '控制配置未通过检查'
        if not a.get('graph_ready') or not a.get('driver_gate_verified'):return '底盘控制链尚未通过检查'
        watchdog=a.get('driver_watchdog_state') or {}
        if watchdog.get('latched') and watchdog.get('reason')=='startup_reset_required':
            return '驱动启动保护，运动未放行'
        if a.get('fault'):return fault_detail(a['fault'])
        if a.get('driver_watchdog_required') and not a.get('driver_watchdog_ready'):return '底盘驱动保护未解除'
        if not s.get('control_owner') or a.get('owner')!=s.get('control_owner'):return '底盘控制权尚未交接给本面板'
        return ''

    def update_navigation_ui(self, *, refresh_tools=True):
        loaded=self.document is not None;matching=self.navigation_map_matches()
        busy=self.latest.get('busy',False)
        recovery=self.latest.get('motion_recovery_required',False)
        stopped=self.latest.get('software_stop',False) or recovery
        manual=self.keyboard.armed or self.latest.get('manual',False) or self.latest.get('manual_stop_pending',False)
        reset_pending=bool(self.latest.get('stop_reset_pending'))
        block=self.update_devices_ui()
        issue=self.control_issue()
        a=self.latest.get('arbiter',{})
        self.release_stop_button.setVisible(bool(stopped and not self.docking_active))
        self.release_stop_button.setEnabled(stopped and not self.offline and not reset_pending and not self.docking_active
                                            and self.assist_token is None and not self.cleanup)
        if stopped:
            label,note,_=recovery_hint(self.latest,issue)
            self.release_stop_button.setText(label)
            if self.docking_active:note='先在机械臂区确认收拢，再单独确认底盘。'
            elif self.assist_token is not None:note='辅助定位中，底盘保持停车保护。'
        elif not block and issue and (self.base_process or self.latest.get('odom_age',math.inf)<=1):note=issue
        else:note='停止按钮仅停止底盘，不控制机械臂。'
        self.stop_note.setText(note)
        ui.tag(self.stop_note,'warn' if stopped or reset_pending else '')
        details='\n'.join(str(x) for x in (a.get('fault'),a.get('graph_reason'),a.get('release_errors'),
            (a.get('driver_watchdog_state') or {}).get('reason')) if x)
        self.stop_note.setToolTip(details or note)
        self.release_stop_button.setToolTip('仅在现场确认停稳并排除故障后操作，反馈不足时只恢复面板。')
        arm_block='机械臂工具运行中或状态未确认' if self.arm_tool_busy() else ''
        manual_reason=block or (note if stopped or reset_pending else '') or arm_block or (
            '请先连接底盘并等待里程计' if self.latest.get('odom_age',math.inf)>1 else
            '请先结束导航' if busy else '键盘已开启或正在停车' if manual else issue)
        self.manual_button.setEnabled(not manual_reason)
        self.manual_button.setToolTip(manual_reason or '需要现场确认，手动控制不自动避障。')
        localized=matching and self.latest.get('pose_age',math.inf)<=1.
        initial_ready=matching and self.latest.get('initial_ready',False)
        ready=localized and self.latest.get('nav_ready',False) and self.latest.get('scan_age',math.inf)<=1 and self.latest.get('odom_age',math.inf)<=1
        map_text='地图已加载：'+Path(self.document.yaml_path).name if loaded else '地图未加载'
        if self.offline:phase='离线预览';hint='可编辑地图、充电点并标记位置；实车定位需正常模式启动。'
        elif self.cleanup:phase='正在关闭服务';hint='等待导航取消和进程退出；完成后可重新启动。'
        elif self.backend_failure and self.mode is None:phase='定位 / 建图启动失败';hint=self.backend_failure+'\n地图仍已加载；修正后重新启动定位导航。'
        elif self.mode=='mapping':phase='正在建图' if self.latest_map_seen else '建图启动中，等待首张地图';hint='先保存新地图，再停止建图，最后点“启动定位与导航”。'
        elif self.mode=='navigation' and not matching:phase='正在定位另一张地图';hint='导航正在使用 '+Path(self.active_map).name+'；请加载该地图，或停止当前模式后切换。'
        elif matching and not initial_ready:phase='定位节点启动中';hint='可先标记初始位置；等待定位节点就绪后应用。若启动失败，原因会显示在这里。'
        elif matching and not localized:phase='等待车辆初始位置';hint='点“雷达辅助定位”，粗点车身位置并向车头拖动，核对后确认。'
        elif matching and not self.latest.get('nav_ready'):
            phase='已定位，导航准备中';hint='等待规划和控制服务，无需重新定位。'
        elif matching and not ready:phase='已定位，等待雷达或里程计';hint='检查雷达、里程计反馈。'
        elif matching:phase='定位就绪';hint='先检查雷达与地图重合，再选目标位置和朝向，确认后导航。'
        elif self.mode is None and any(n in self.latest.get('nodes',[]) for n in ('amcl','map_server','nav2_container','slam_gmapping','slam_toolbox')):
            phase='检测到已有建图 / 定位服务';hint='可能由上次面板或其他窗口启动。请先核对“导航服务操作 → 关闭定位 / 建图服务”。'
        else:phase='定位未启动';hint='地图已加载，可先标车辆位置，点击“启动定位与导航”后应用初始位置。' if loaded else '先加载已有地图，也可以独立使用设备连接和键盘操控。'
        if recovery:phase='底盘运动未放行 · '+phase
        elif stopped:phase='底盘运动未放行 · '+phase
        self.state.setText(phase);self.nav_help.setToolTip(hint);self.nav_help.setText(phase)
        self.state.setToolTip(map_text+'\n'+hint)
        ui.tag(self.state,'warn' if stopped or self.backend_failure else '')
        self.initial_button.setEnabled(loaded and not busy)
        self.initial_button.setToolTip('先结束当前导航任务' if busy else '只标记位置和朝向；加载地图后即可使用，无需充电点')
        self.goal_button.setEnabled(loaded)
        can_apply=not self.offline and not self.stopping_backend and initial_ready and self.initial_pose is not None and not busy and not manual
        self.apply_initial_button.setEnabled(can_apply and not arm_block)
        self.apply_initial_button.setToolTip(arm_block or ('标记位置后启动本图定位，待车辆停稳再应用' if not can_apply else '发布初始定位，不发运动命令'))
        if self.initial_pose:
            x,y,yaw=self.initial_pose
            self.initial_note.setText('起点 X {:.2f} · Y {:.2f} · {:.1f}°'.format(x,y,math.degrees(yaw)))
        else:self.initial_note.setText('尚未设置起点')
        self.update_assist()
        if self.stopping_backend:block='正在停止定位或建图，请等待进程退出'
        block=block or arm_block
        can_go=not block and ready and not busy and not manual and not stopped and not reset_pending and self.assist_token is None
        reason=issue if can_go else ''
        if can_go and not reason:
            try:
                scope(self.latest)
                sample_now(self.latest,time.monotonic())
            except (CycleError,KeyError) as e:reason='去程记录未就绪：'+str(e)
            if not reason and (self.latest.get('raw_stationary_s',0)<2 or self.latest.get('raw_stationary_samples',0)<3):
                reason='等待原始里程连续停稳 2 秒'
        can_go=can_go and not reason
        self.free_go_button.setEnabled(can_go and self.free_goal is not None)
        i=self.list.currentRow()
        self.go_button.setEnabled(can_go and self.stations is not None and i>=0 and self.stations.points[i]['pre_dock'] is not None)
        self.refresh_go_status(reason or block)
        if matching and getattr(self,'nav_started_at',None) is not None:
            now=time.monotonic()
            if ready and self.nav_ready_at is None:
                self.nav_ready_at=now
                self.log('定位、导航和传感器就绪',elapsed_s=now-self.nav_started_at)
            if self.go_button.isEnabled():
                self.log('充电点去程首次可用',elapsed_s=now-self.nav_started_at,
                         after_ready_s=now-self.nav_ready_at)
                self.nav_started_at=None

        if refresh_tools:self.update_docking_ui()

    def refresh_go_status(self,why=''):
        reasons=navigation_reasons(self.latest,offline=self.offline,loaded=self.document is not None,
            matching=self.navigation_map_matches(),mode=self.mode,cleanup=bool(self.cleanup),
            docking=self.docking_active,manual=self.keyboard.armed or self.latest.get('manual',False) or
            self.latest.get('manual_stop_pending',False),backend_failure=self.backend_failure)
        if why:reasons.insert(0,why)
        if self.latest.get('nav2_pause',{}).get('phase','idle')!='idle':
            reasons.append('Nav2导航已暂停或暂停未完成；原始里程计返程保留，新导航需结束本轮后重开面板及定位导航')
            self.free_go_button.setEnabled(False);self.go_button.setEnabled(False)
        free=list(reasons)
        if self.free_goal is None:free.append('请先在地图选择目标位置和朝向')
        station=list(reasons);i=self.list.currentRow()
        dock=self.stations.points[i]['pre_dock'] if self.stations and i>=0 else None
        if self.stations is None or i<0:station.append('请先选择一个充电点')
        elif dock is None:station.append('选中充电点尚未设置预停靠位')
        dock_pose=(dock['x_m'],dock['y_m'],dock['yaw_rad']) if dock else None
        free_issue=self.wall_issue(self.free_goal,self.latest)
        dock_issue=self.wall_issue(dock_pose,self.latest,station=True)
        if free_issue:
            free.insert(0,free_issue);self.free_go_button.setEnabled(False)
        if dock_issue:
            station.insert(0,dock_issue);self.go_button.setEnabled(False)
        warnings=list(dict.fromkeys(s for s in (dock_issue,free_issue) if s))
        self.wall_note.setText('  ·  '.join(['橙带 5 cm · 仅导航，原路返程不绕障',*warnings]))
        self.wall_note.setVisible(self.canvas.wall_item is not None)
        free_text=button_status(self.free_go_button.isEnabled(),free)
        station_text=button_status(self.go_button.isEnabled(),station)
        if self.stations and i>=0:station_text=self.stations.points[i]['name']+' · '+station_text
        self.free_go_button.setToolTip(free_text);self.go_button.setToolTip(station_text)
        ready=self.free_go_button.isEnabled() or self.go_button.isEnabled()
        self.go_status.setText('去程就绪' if ready else (warnings or free or station or ['等待目标'])[0])
        self.go_status.setToolTip('选定目标：'+free_text+'\n预停靠位：'+station_text)

    def docking_guard(self):
        if self.docking_active:
            self.error('机械臂占用底盘：结束工具后，现场确认收拢并释放底盘。')
            return True
        return False

    def update_docking_ui(self):
        self.update_arm_tools_ui()

    def release_docking(self):
        self.release_arm_hold()

    def repaint_map(self):
        self.update_page_tabs()
        if self.views.currentIndex()!=0:return
        if self.assist_preview is not None:
            r=self.assist_preview
            self.canvas.draw([],-1,r['pose'],r['scan'],initial=self.assist_seed,assisted=True)
            return
        overlay=(self.view_mode=='live' and self.mode=='mapping') or (self.view_mode=='saved' and self.navigation_map_matches())
        pose=self.latest.get('pose') if overlay and self.latest.get('pose_age',math.inf)<=1 else None
        scan=self.latest.get('scan_world',[]) if overlay and self.latest.get('scan_age',math.inf)<=1 else []
        points=self.stations.points if self.stations and self.view_mode=='saved' else []
        self.canvas.draw(points,self.list.currentRow(),pose,scan,self.latest.get('path',[]) if overlay and self.mode=='navigation' else [],self.target if self.view_mode=='saved' else None,initial=self.initial_pose if self.view_mode=='saved' else None)
    def tick(self):
        self.refresh_arm_presence()
        if self.bridge:
            self.latest=self.bridge.snapshot();self.graph_ready=self.latest['graph_ready']
            self.sync_motion_recovery()
            while not self.bridge.events.empty():
                event=self.bridge.events.get_nowait();self.assist_event(event);self.log(event.pop('event'),**event)
            s=self.latest
            if self.mode=='mapping' and s['grid'] is not None and s['grid_seq']!=self.live_seq:
                self.live_document=MapDocument.from_grid(s['grid'])
                if self.view_mode=='live':
                    self.canvas.set_document(self.live_document,fit=self.live_seq<0)
                    if self.live_seq<0:self.hint.setText('实时建图 · 请用新名称保存，保留原图与点位。')
                self.live_seq=s['grid_seq'];self.latest_map_seen=time.monotonic()
            self.sensors.setText('雷达 {} · 里程计 {} · 定位 {}'.format('{:.1f} Hz ✓'.format(s['scan_hz']) if s['scan_age']<=1 else '无新数据',
                '✓' if s['odom_age']<=1 else '等待','✓' if s['pose_age']<=1 else '等待初始位置/TF'))
            if s['pose'] and s['pose_age']<=1:
                x,y,a=s['pose'];self.pose_label.setText('底盘 X {:.3f} m   Y {:.3f} m   朝向 {:.1f}°   v {:.3f} m/s'.format(x,y,math.degrees(a),s['velocity'][0]))
            else:self.pose_label.setText('底盘位姿 · 暂无有效定位')
            status=s['status']+(' · 剩余 {:.2f} m'.format(s['distance']) if s['distance'] is not None else '')
            self.nav_label.setText(status)
            if self.target and s.get('goal_status')==4 and s['pose_age']<=1:
                p=s['pose'];err=math.hypot(p[0]-self.target[0],p[1]-self.target[1]);angle=math.atan2(math.sin(p[2]-self.target[2]),math.cos(p[2]-self.target[2]))
                self.nav_label.setText('导航成功（Nav2容差）· 定位误差 {:.3f} m / {:.1f}°\n不是对接许可；等待连续停稳并现场确认'.format(err,abs(math.degrees(angle))))
        self.power_label.setText(power_text(self.latest.get('power',{}),self.latest.get('power48',{})))
        self.update_readouts()
        target=self.latest.get('manual_target',(0.,0.)) if self.latest.get('manual') else (0.,0.)
        if not self.offline and self.latest.get('odom_age',math.inf)<=1:
            v,w=self.latest['velocity']
            self.steering_note.setText('键盘意图 {:.3f} m/s · {:+.3f} rad/s\n里程计 {:.3f} m/s · {:+.3f} rad/s（非舵角）'.format(*target,v,w))
        else:self.steering_note.setText('暂无键盘指令与里程计对照')
        self.speed_combo.setEnabled(not self.keyboard.armed)
        can_start=not self.offline and self.backend is None and not self.disconnecting and time.monotonic()>=self.feedback_clear_at
        self.mapping_button.setEnabled(can_start)
        self.nav_button.setEnabled(can_start and self.document is not None)
        self.save_map_button.setEnabled(self.mode=='mapping' and self.saver is None and bool(self.latest_map_seen) and not self.stopping_backend)
        self.stop_button.setEnabled(self.backend is not None and not self.stopping_backend and not self.saver)
        self.update_navigation_ui(refresh_tools=False)
        if not self.chassis_session:
            if self.assist_token is not None:route='辅助定位期间，去程和返程暂停'
            elif self.docking_active:route='去程 · 机械臂占用底盘'
            elif self.latest.get('software_stop') or self.latest.get('motion_recovery_required'):route='可静止定位 · 运动前核对顶部提示'
            else:route=self.go_status.text()
            self.route_note.setText(route)
            self.route_note.setToolTip(self.go_status.toolTip())
        self.cancel_button.setEnabled(bool(self.latest.get('busy')))
        if self.stations:
            dirty=self.stations.dirty or self.form_dirty
            self.point_note.setText(('有未保存修改' if dirty else '点位已保存')+' · 不改变车辆初始位置')
            self.save_points_button.setText('保存修改' if dirty else '保存点位')
            ui.tag(self.save_points_button,'unsaved' if dirty else '')
        if self.cleanup:
            for button in (self.connect_button,self.disconnect_button,self.nav_button,self.mapping_button,self.manual_button,self.initial_button,self.apply_initial_button,self.go_button,self.free_go_button,self.recovery_button,self.stop_button):button.setEnabled(False)
        else:self.recovery_button.setEnabled(not self.offline)
        self.update_route()  # Refreshes return UI even without a recording.
        self.tick_arm_tools()  # Final tool and chassis interlocks for this tick.
        self.follow_test_camera()
        self.repaint_map()
    def request_exit_stop(self):
        if self.bridge:
            try:self.bridge.emergency_stop(reason='panel_close',detail='用户关闭面板')
            except Exception as error:self.log('退出停车请求未能提交；请现场确认实体停车',error=str(error))

    def cleanup_services(self,exit_after=False):
        if self.cleanup:return
        if self.offline and not exit_after:self.error('离线预览不会关闭真实服务。');return
        if self.saver:self.error('地图正在保存，请等待保存结束再关闭服务。');return
        group=int(self.base_process.processId()) if exit_after and self.base_process else None
        processes=find_services(ROOT,device_group=group) if not self.offline else []
        if not processes:
            if exit_after:
                self.request_exit_stop()
                self.allow_close=True;QtCore.QTimer.singleShot(0,self.close)
            else:self.log('未发现残留建图/定位进程，可重新启动。')
            return
        listing='\n'.join('{}  {}'.format(p['pid'],' '.join(p['argv'][:3])) for p in processes)
        action='停止以下建图/定位及本面板设备进程，并退出面板？' if exit_after else '关闭以下建图 / 定位服务？底盘、雷达连接保留。'
        if not self.confirm(action+'\n请现场确认车辆已停稳。将请求底盘停车；关闭面板不停止独立机械臂终端。\n未保存的实时建图会丢失，已保存地图和点位保留。\n'+listing):return
        self.keyboard.disarm('关闭服务')
        if exit_after:self.request_exit_stop()
        self.cleanup={'processes':processes,'exit':exit_after,'phase':'cancel','deadline':time.monotonic()+8.}
        self.stopping_backend=True
        if self.latest.get('busy'):self.cancel_navigation()
        self.cleanup_timer.start();self.log('准备关闭服务',exit_after=exit_after,pids=[p['pid'] for p in processes])
        self.update_navigation_ui()

    def poll_cleanup(self):
        job=self.cleanup
        if not job:return
        if job['phase']=='cancel':
            v,w=self.latest.get('velocity',(0.,0.))
            moving=self.latest.get('odom_age',math.inf)<=1 and (abs(v)>.01 or abs(w)>.02)
            if not job['exit'] and (self.latest.get('busy') or moving or self.latest.get('manual_stop_pending')):
                if time.monotonic()>job['deadline']:
                    self.cleanup_timer.stop();self.cleanup=None;self.stopping_backend=False
                    self.error('导航取消或停稳尚未确认，未关闭控制进程。请先现场停稳并检查导航状态，再重试关闭。')
                return
            self.log('提交服务退出',results=send_signal(shutdown_targets(job['processes'])))
            job.update(phase='wait',deadline=time.monotonic()+20.);return
        alive=remaining(job['processes'])
        if not alive:
            self.cleanup_timer.stop();self.cleanup=None;self.backend_failure=''
            self.log('所选服务进程已退出；已保存地图和点位保留')
            if self.bridge:self.bridge.reset_view()
            self.update_navigation_ui()
            if job['exit']:self.allow_close=True;self.close()
            return
        if time.monotonic()<job['deadline']:return
        self.cleanup_timer.stop()
        if job['phase']=='force':
            self.cleanup=None;self.stopping_backend=False
            self.error('仍有进程未退出：'+', '.join(str(p['pid']) for p in alive));return
        if not job['exit'] and self.latest.get('busy'):
            self.cleanup=None;self.stopping_backend=False;self.error('检测到导航任务，未强制关闭。请先取消任务并停稳。');return
        if not self.confirm('以下进程未正常退出：'+', '.join(str(p['pid']) for p in alive)+'\n确认车辆已停稳，强制关闭这些进程？不会删除已保存地图或点位。'):
            self.cleanup=None;self.stopping_backend=False;return
        self.log('强制关闭残留进程',results=send_signal(alive,signal.SIGKILL))
        job.update(phase='force',deadline=time.monotonic()+3.);self.cleanup_timer.start()

    def closeEvent(self,event):
        self.note_base_stop('面板关闭，序列不自动恢复')
        if not self.allow_close:
            event.ignore()
            if self.cleanup:return
            if not self.dirty_guard():return
            if self.arm_tool_busy() and not self.confirm('关闭面板不会停止独立机械臂终端或机械臂运动。\n请继续在现场监护并使用机械臂自己的停止方式。底盘占用状态保留，重开不会自动恢复动作。\n关闭面板？'):return
            self.cleanup_services(exit_after=True);return
        self.keyboard.disarm('关闭窗口')
        self.timer.stop();self.manual_timer.stop();self.cleanup_timer.stop()
        self.close_arm_presence()
        self.assist_pool.shutdown(wait=False,cancel_futures=True)
        self.camera_page.stop()
        self.camera_page.decoder.shutdown(wait=True,cancel_futures=True)
        if self.bridge:
            try:self.bridge.close()
            except Exception as error:self.log('面板连接退出异常；未证明车辆或机械臂停止',error=str(error))
        self.events.close();self.console.close();event.accept()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--offline',action='store_true');args=parser.parse_args()
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_DontUseNativeDialogs)
    app=W.QApplication(sys.argv);app.setApplicationName('Charging Navigation')
    app.setLayoutDirection(QtCore.Qt.LeftToRight)
    lock=QtCore.QLockFile('/tmp/charging_navigation_panel.lock');lock.setStaleLockTime(0)
    if not lock.tryLock(0):W.QMessageBox.information(None,'面板已运行','请使用已打开的充电导航工作台。');return
    window=Window(args.offline);window.showMaximized();sys.exit(app.exec_())

if __name__=='__main__':main()
