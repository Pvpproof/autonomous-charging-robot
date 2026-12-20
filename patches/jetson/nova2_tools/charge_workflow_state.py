#!/usr/bin/env python3
"""Workflow process/file lifecycle only. Never sends robot commands."""
import os,sys,json,time,signal,shlex,uuid
from functools import lru_cache
from pathlib import Path
ROOT=Path('/home/nvidia/charging_socket_vision/results/realtime_runs')
VISION=Path('/home/nvidia/charging_socket_vision')
LIVE=VISION/'pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3/live_results/latest_pose_readonly.json'
ICP=VISION/'results/v3_diagnostics/latest_pose_readonly.json'

def atomic(path,data):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 tmp=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp');tmp.write_text(json.dumps(data,indent=2,allow_nan=False));tmp.replace(path)

_split_pattern=lru_cache(maxsize=16)(shlex.split)
def matches(args,needle):
 tokens=_split_pattern(needle)
 if not tokens:return False
 # Never match shell command strings, grep/awk, or this helper's own arguments.
 executable=Path(args[0]).name if args else ''
 if not (executable in ('python3','python','ros2','rviz2','ros2_control_node','robot_state_publisher') or executable.startswith('python3.')):
  return False
 i=0
 if executable.startswith('python'):
  i=1
  while i<len(args) and args[i] in ('-B','-u','-Bu','-uB'):i+=1
 if i>=len(args):return False
 if tokens[0].endswith('.launch.py'):
  if Path(args[i]).name!='ros2' or args[i+1:i+2]!=['launch']:return False
  i+=2
 if i>=len(args):return False
 first=(args[i]==tokens[0] or ('/' not in tokens[0] and Path(args[i]).name==tokens[0]))
 return first and args[i+1:i+len(tokens)]==tokens[1:]

def processes(*,include_start=False,accept=None):
 out={}
 for p in Path('/proc').iterdir():
  if not p.name.isdigit():continue
  try:
   args=[x.decode(errors='replace') for x in (p/'cmdline').read_bytes().split(b'\0') if x]
   if accept is not None and not accept(args):continue
   stat=(p/'stat').read_text().rsplit(')',1)[1].split()
   if stat[0]!='Z':
    row=(int(stat[1]),args)
    out[int(p.name)]=(*row,stat[19]) if include_start else row
  except (OSError,ValueError,IndexError):pass
 return out

def pids(needle):return [pid for pid in processes(accept=lambda args:matches(args,needle)) if pid!=os.getpid()]

def stop(needle,*others):
 patterns=(needle,*others)
 table=processes(include_start=True)
 parents={pid for pid,(_,args,_) in table.items()
          if pid!=os.getpid() and any(matches(args,pat) for pat in patterns)}
 if not parents:return False
 allp=set(parents)
 while True:
  more={pid for pid,(ppid,_,_) in table.items() if ppid in allp}-allp
  if not more:break
  allp.update(more)
 # Remember process identities so PID reuse cannot terminate unrelated processes.
 def still_running(pid):
  try:stat=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
  except (FileNotFoundError,ProcessLookupError):return False
  return stat[0]!='Z' and stat[19]==table[pid][2]
 def alive():
  return [pid for pid in allp if still_running(pid)]
 def send(ids,sig):
  for pid in ids:
   if still_running(pid):
    try:os.kill(pid,sig)
    except ProcessLookupError:pass
 send(parents,signal.SIGINT)
 for duration,sig in [(4.0,signal.SIGTERM),(2.0,signal.SIGKILL),(1.0,None)]:
  deadline=time.monotonic()+duration
  while alive() and time.monotonic()<deadline:time.sleep(.1)
  if not alive():return True
  if sig is not None:send(alive(),sig)
 pending=alive()
 if pending:raise RuntimeError('程序未退出，PID '+str(pending))
 return True

def cameras_idle():
 import subprocess
 devices=list(Path('/dev').glob('video*'))
 if not devices:return False
 try:
  result=subprocess.run(['/usr/bin/fuser',*devices],capture_output=True,timeout=1)
 except (OSError,subprocess.TimeoutExpired):return False
 return result.returncode==1 and not result.stdout and not result.stderr

def assert_idle():
 if pids('/home/nvidia/nova2_tools/execute_pending_trajectory.py'):
  raise RuntimeError('轨迹执行器仍运行，禁止重置流程或回位')

def home_check():
 report=ROOT/'latest_insertion_execution_feedback.json'
 trajectory=ROOT/'last_inserted_trajectory.json'
 if not report.exists() and not trajectory.exists():return 'clear'
 d=json.loads(report.read_text())
 plan=json.loads(trajectory.read_text())
 if not d.get('plan_id') or d['plan_id']!=plan.get('plan_id'):
  raise RuntimeError('插入反馈与轨迹编号不一致，请现场核实')
 retracted=d.get('retracted',False)
 if not isinstance(retracted,bool):raise RuntimeError('退枪标记无效')
 if retracted:
  if d.get('retraction_status')=='succeeded' or d.get('retraction_method')=='operator_confirmed_clear_then_verified_home':
   return 'clear'
  raise RuntimeError('缺少已退枪的确认记录')
 if d.get('retraction_status'):raise RuntimeError('上次退枪结果不明，请现场核实')
 if d.get('executor') not in ('contact_steps','cartesian_once'):raise RuntimeError('无法识别插入记录')
 if d.get('status') in ('uncertain','rejected','stopped','failed'):return 'manual'
 if d.get('status')!='succeeded':raise RuntimeError('插入结果缺失或无法识别')
 cycle=json.loads((ROOT/'workflow_cycle.json').read_text())
 if not plan.get('cycle_id') or plan['cycle_id']!=cycle.get('cycle_id'):
  raise RuntimeError('未退枪的插入轨迹不属于当前周期，禁止自动回退')
 return 'retreat'

def invalidate(reason):
 ROOT.mkdir(parents=True,exist_ok=True)
 for path in [LIVE,ICP]:
  atomic(path,dict(pose_valid=False,pose_fresh=False,planning_ready=False,
      T_camera_from_socket=None,T_camera_from_socket_raw=None,reason=reason,write_time_host=time.time()))
 atomic(ROOT/'latest_camera_plan_request.json',dict(status='invalid',reason=reason,updated_at=time.time()))
 atomic(ROOT/'latest_camera_socket_target.json',dict(pose_valid=False,T_base_from_socket=None,reason=reason))

FILES=['pending_insertion_trajectory.json','latest_planning_attempt.json','pending_trajectory.json','pending_camera_trajectory.json','pending_gun_trajectory.json',
 'frozen_pnp_v3_request.json','frozen_pnp_v3_socket_target.json',
 'latest_camera_plan_request.json','latest_camera_socket_target.json','camera_target_pose_cache.json',
 'latest_camera_pose_selection.json','latest_gun_pose_selection.json','latest_gun_prepose_plan_only.json',
 'last_dispatched_trajectory.json','latest_gun_execution_feedback.json','workflow_cycle.json','latest_camera_execution_feedback.json']

# The insertion planner needs the target and the verified gun execution from
# this cycle after the visualization stage has been closed. These are current
# state, not a historical cycle archive; the next start/home clears them.
INSERTION_STATE={'frozen_pnp_v3_request.json','frozen_pnp_v3_socket_target.json',
 'latest_camera_pose_selection.json','latest_gun_prepose_plan_only.json',
 'last_dispatched_trajectory.json','latest_gun_execution_feedback.json'}

def transition(event):
 assert_idle();ROOT.mkdir(parents=True,exist_ok=True)
 if event=='started' and home_check()!='clear':
  raise RuntimeError('尚未确认退枪，已保留原周期。请现场核实后先完成回位。')
 for name in FILES:
  if name!='workflow_cycle.json' and not (event=='completed' and name in INSERTION_STATE):
   (ROOT/name).unlink(missing_ok=True)
 invalidate(event)
 try:previous=json.loads((ROOT/'workflow_cycle.json').read_text())
 except (OSError,ValueError):previous={}
 cycle_id=uuid.uuid4().hex if event=='started' else previous.get('cycle_id',uuid.uuid4().hex)
 atomic(ROOT/'workflow_cycle.json',dict(cycle_id=cycle_id,status=event,updated_at=time.time()))
 label='枪头预备位状态' if event=='completed' else '流程状态'
 print(f'{label}: {event}  cycle_id={cycle_id}',flush=True)

def main():
 action=sys.argv[1];arg=sys.argv[2] if len(sys.argv)>2 else ''
 if action=='pids':print('\n'.join(map(str,pids(arg))))
 elif action=='has':return 0 if pids(arg) else 1
 elif action=='stop':stop(arg)
 elif action=='stop-stack':
  stop(*sys.argv[2:])
 elif action in ('stop-group','stop-vision','stop-before-test','stop-if-idle','release-camera'):
  if not sys.argv[2:]:raise ValueError('empty stop group')
  stopped=False
  for pattern in sys.argv[2:]:
   if stop(pattern):stopped=True
  if action=='release-camera':
   # Handoff after a verified pre-alignment. The planner, bridge and camera
   # must all exit before checking whether another owner holds the device.
   deadline=time.monotonic()+2.
   while not cameras_idle():
    if time.monotonic()>=deadline:raise RuntimeError('相机释放未确认，不启动 V3')
    time.sleep(.1)
  elif action=='stop-vision' or (action in ('stop-before-test','stop-if-idle') and (stopped or not cameras_idle())):
   time.sleep(2)
 elif action=='home-check':
  assert_idle()
  print(home_check())
 elif action=='assert-idle':assert_idle()
 elif action=='transition':transition(arg)
 else:raise ValueError('unknown lifecycle action')
 return 0
if __name__=='__main__':
 try:sys.exit(main())
 except Exception as e:print('[流程拒绝]',str(e),file=sys.stderr);sys.exit(2)
