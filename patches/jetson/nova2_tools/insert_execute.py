#!/usr/bin/env python3
"""Submit the saved insertion trajectory; no torque or source-frame estimator."""
import json,math,os,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from dobot_msgs_v4.srv import GetAngle,RobotMode
from std_srvs.srv import Trigger
from prepare_insertion_target import atomic
ROOT=Path('/home/nvidia/charging_socket_vision/results/realtime_runs')
P=ROOT/'pending_insertion_trajectory.json';REPORT=ROOT/'latest_insertion_execution_feedback.json'

def print_axis_preview(plan):
 """Compare the same nominal gun line to each saved socket plane. Display only."""
 import numpy as np
 tcp=np.asarray(plan['insertion_start_tcp_base'],float)
 axis=tcp[:3,2]
 def pitch(v):
  return math.degrees(math.atan2(v[2],math.hypot(v[0],v[1])))
 depth=float(plan['insertion_depth_mm'])
 print('[枪轴预览] 基座水平为 0°，向上为正。枪轴 %+.2f°，沿轴 %.0f mm 时高度变化 %+.2f mm。'%(
       pitch(axis),depth,depth*axis[2]))
 fusion=plan.get('fusion') or {}
 sources=[('融合',plan['T_base_from_socket'])] if fusion.get('enabled') else [('目标',plan['T_base_from_socket'])]
 if fusion.get('enabled'):
  sources.extend([('ICP',fusion['T_base_from_socket_icp']),('V3',fusion['T_base_from_socket_v3'])])
 print('[口面估计] 已含现有补偿，沿各自口面 +X、+Y 计，+Y 向上。仅供核对，非接触测量。')
 for label,matrix in sources:
  socket=np.asarray(matrix,float)
  start=socket[:3,:3].T@(tcp[:3,3]-socket[:3,3])*1000
  direction=socket[:3,:3].T@axis
  if direction[2]>=0 or not 0<=-start[2]/direction[2]<=depth:
   print('  %s  计划线段未穿过该口面'%label)
   continue
  hit=start-direction*(start[2]/direction[2])
  print('  %s  口轴 %+.2f°，预计口面交点 X %+.2f mm，Y %+.2f mm'%(
        label,pitch(-socket[:3,2]),hit[0],hit[1]))

class E(Node):
 def __init__(self):
  super().__init__('charge_robot_position_insertion')
  self.action=ActionClient(self,FollowJointTrajectory,'/nova2_group_controller/follow_joint_trajectory')
  self.angle=self.create_client(GetAngle,'/dobot_bringup_ros2/srv/GetAngle')
  self.mode=self.create_client(RobotMode,'/dobot_bringup_ros2/srv/RobotMode')
  self.stop_client=self.create_client(Trigger,'/charge_robot/trajectory_adapter_stop')
  self.active=None;self.submitted=False
 def wait(self,future,timeout):
  rclpy.spin_until_future_complete(self,future,timeout_sec=timeout)
  if not future.done() or future.result() is None:raise RuntimeError('服务或轨迹响应超时；执行状态未确认')
  return future.result()
 def read(self,client,request):
  if not client.wait_for_service(timeout_sec=5):raise RuntimeError('服务不可用 '+client.srv_name)
  for attempt in range(2):
   future=client.call_async(request)
   try:result=self.wait(future,5)
   except RuntimeError as error:
    future.cancel()
    if attempt==0:
     print('[重试只读查询] '+client.srv_name,flush=True)
     continue
    raise RuntimeError('只读查询超时 '+client.srv_name+'；未取得状态响应') from error
   if result.res!=0:raise RuntimeError('读取失败 '+client.srv_name+' res='+str(result.res))
   return result.robot_return
 def joints(self):
  values=[float(x) for x in self.read(self.angle,GetAngle.Request()).strip().strip('{}').split(',')]
  if len(values)!=6 or not all(math.isfinite(x) for x in values):raise RuntimeError('GetAngle关节数据无效')
  return [math.radians(x) for x in values]
 def cancel(self):
  if not self.submitted:return
  # Cancellation failure must not prevent the independent adapter stop request.
  if self.active is not None:
   try:self.active.cancel_goal_async()
   except Exception as e:print('取消提交失败:',e)
  if self.stop_client.service_is_ready():
   try:self.wait(self.stop_client.call_async(Trigger.Request()),2)
   except Exception as e:print('适配器停止请求未确认:',e)
  print('已请求取消/停止；未确认实际停止，请核实机械臂状态。')
 def run(self):
  saved=P.read_text();d=json.loads(saved)
  from prepare_insertion_target import prepare
  prepare()
  source=json.loads((ROOT/'last_dispatched_trajectory.json').read_text())
  if d.get('source_gun_plan_id')!=source.get('plan_id') or d.get('cycle_id')!=source.get('cycle_id'):raise RuntimeError('插入轨迹不属于本轮gun预备位')
  if d.get('planning_ready') is not True or not 0<float(d.get('insertion_depth_mm',0))<=75:raise RuntimeError('没有有效的75mm以内插入轨迹，请重新insert-plan；旧80mm计划不再接受')
  step=None
  if os.environ.get('CHARGE_SCAN_TEST')=='1':
   from panel_steps import PanelStep
   step=PanelStep(ROOT,d)
   if step.stage!='insertion':raise RuntimeError('不是本轮插入轨迹')
   print_axis_preview(d)
   step.ask_insertion()
   prepare()
  else:
   if not sys.stdin.isatty():return 2
   import termios
   termios.tcflush(sys.stdin.fileno(),termios.TCIFLUSH)
   if input('普通位置插入（无力控/扭矩接触判断）。确认路径安全、急停可触及；按Enter插入，其他取消：').strip():return 2
  if not self.action.wait_for_server(timeout_sec=10):raise RuntimeError('FollowJointTrajectory action不可用')
  if self.read(self.mode,RobotMode.Request()).strip()!='{5}':raise RuntimeError('机械臂未处于静止使能状态')
  q=self.joints()
  if max(abs(a-b) for a,b in zip(q,d['points'][0]['positions']))>math.radians(.1):raise RuntimeError('实际起点与插入计划不一致，请重新insert-plan')
  if P.read_text()!=saved:raise RuntimeError('确认期间轨迹已改变，请重新确认')
  scale=max(1.,float(os.environ.get('INSERTION_TIME_SCALE','1.')))
  if not math.isfinite(scale):raise RuntimeError('插入时间倍率无效')
  traj=JointTrajectory();traj.joint_names=d['joint_names']
  for x in d['points']:
   p=JointTrajectoryPoint();p.positions=x['positions'];t=x['time_from_start'];ns=round((t['sec']+t['nanosec']/1e9)*scale*1e9)
   p.time_from_start.sec,p.time_from_start.nanosec=divmod(ns,1000000000);traj.points.append(p)
  if step:
   step.ready(self)
   prepare()
   if P.read_text()!=saved:raise RuntimeError('复核期间插入计划已变化，未发送')
  # Keep the complete original path, including its start, for insert-back/home.
  previous=ROOT/'last_inserted_trajectory.json'
  if step:
   saved_records={path:json.loads(path.read_text()) if path.exists() else None for path in (previous,REPORT)}
  report=dict(stage='insertion',executor='cartesian_once',status='uncertain',plan_id=d['plan_id'],insertion_depth_mm=d['insertion_depth_mm'],motion_commands_sent=False,contact_monitoring=False,insertion_axis=d['insertion_axis'])
  try:
   g=FollowJointTrajectory.Goal();g.trajectory=traj
   atomic(previous,d)
   report['motion_commands_sent']=True;atomic(REPORT,report);self.submitted=True
   if step:
    try:out=step.send(self.action,g)
    except BaseException:
     self.submitted=False  # PanelStep handles stop and late acceptance together.
     raise
    rejected=out is None
   else:
    self.active=self.wait(self.action.send_goal_async(g),10)
    rejected=not self.active.accepted
   if rejected:
    self.active=None;self.submitted=False;report.update(status='rejected',motion_commands_sent=False)
    raise RuntimeError('插入轨迹被适配器拒绝；未开始插入')
   if not step:out=self.wait(self.active.get_result_async(),180)
   report.update(action_status=out.status,error_code=out.result.error_code,error_string=out.result.error_string)
   if out.status!=4 or out.result.error_code!=0:raise RuntimeError('插入执行失败 '+out.result.error_string)
   deadline=time.monotonic()+5;stable=0
   while time.monotonic()<deadline:
    actual=self.joints();mode=self.read(self.mode,RobotMode.Request()).strip()
    error=max(abs(math.degrees(a-b)) for a,b in zip(actual,d['points'][-1]['positions']))
    stable=stable+1 if error<=.1 and mode=='{5}' else 0
    if stable>=3:break
    rclpy.spin_once(self,timeout_sec=.1)
   else:raise RuntimeError('执行结束但未确认实际关节到位')
   self.submitted=False;self.active=None
   report.update(status='succeeded',final_joint_rad=actual,endpoint_max_error_deg=error)
   print('普通插入执行完成，关节到位检查通过；未验证锁止或电气连接。')
   return 0
  except BaseException as error:
   report['reason']=str(error);self.cancel();self.submitted=False
   raise
  finally:
   if step and not step.attempted:
    # The final parking check can fail between persisting intent and calling the action.
    for path,record in saved_records.items():
     if record is None:path.unlink(missing_ok=True)
     else:atomic(path,record)
   else:
    report['finished_at']=time.time();atomic(REPORT,report)

def main():
 from panel_steps import init_executor
 init_executor();n=E()
 try:return n.run()
 except (Exception,KeyboardInterrupt) as e:print('INSERT_GO_REFUSED:',e);return 2
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':sys.exit(main())
