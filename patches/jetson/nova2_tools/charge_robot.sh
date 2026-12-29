#!/usr/bin/env bash
# Human-friendly Nova2 charging workflow controller.
# start  : begin a fresh cycle; start/reuse connection + visualization + planning
# status : show component status
# enable : enable the real Nova2 robot after explicit confirmation
# disable: disable the real Nova2 robot after explicit confirmation
# replan : use the latest ICP result and publish a new plan-only trajectory
# stop   : stop visualization/planning stack, leave the connection in place
# disconnect: close the idle arm connection after confirmation
set -eo pipefail

BASE=/home/nvidia
TOOLS=$BASE/nova2_tools
VISION=$BASE/charging_socket_vision
PNP_V3=$VISION/pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3
PNP_V3_BRIDGE=$VISION/pnp_v3_pose_bridge.py
PIDDIR=/tmp/nova2_charge_workflow
workflow_logdir=
workflow_log_index=0
mkdir -p "$PIDDIR"

test_env_loaded=0
source_env() {
  if [[ "$test_env_loaded" == 1 ]]; then return 0; fi
  source "$TOOLS/nova2_env.sh"
}

response_res() {
  python3 - "$1" <<'PYRES'
import re, sys
values = re.findall(r'\bres\s*[:=]\s*(-?\d+)\b', sys.argv[1])
if len(values) != 1:
    sys.exit(1)
print(int(values[0]))
PYRES
}

robot_service() {
  local service="$1"
  local type="$2"
  local response

  if ! has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py'; then
    echo "错误：真实 Nova2 bringup 未运行，请先执行 charge_robot start 或单独启动 bringup。" >&2
    return 2
  fi

  response=$(timeout 12 ros2 service call "$service" "$type" '{}' 2>&1) || {
    echo "服务调用失败：$service" >&2
    echo "$response" >&2
    return 3
  }
  echo "$response"
  local code
  if ! code=$(response_res "$response"); then
    echo "错误：无法确认服务返回码，不继续后续检查。" >&2
    return 4
  fi
  if [[ "$code" != 0 ]]; then
    if [[ "$code" == -4 ]]; then
      echo "错误：控制器返回 res=-4，机器人处于下电状态；请现场确认上电后再手动使能。未自动上电或重试。" >&2
    else
      echo "错误：控制器返回 res=$code。" >&2
    fi
    return 4
  fi
  return 0
}

confirm_robot_action() {
  local action="$1"
  local prompt="${2:-$1}"
  echo
  echo "[安全确认] $prompt"
  echo "确认急停可触及、机械臂工作区无人且无碰撞风险。"
  [[ -t 0 ]] || { echo "需要交互终端确认。"; return 2; }
  read -r -p "按 Enter 继续（也兼容输入 ${action}），其他内容取消：" answer || return 2
  [[ -z "$answer" || "$answer" == "$action" ]]
}

enable_robot() {
  source_env
  if ! confirm_robot_action ENABLE; then
    echo '已取消，未发送使能命令。'
    return 2
  fi
  echo '正在调用 EnableRobot...'
  robot_service '/dobot_bringup_ros2/srv/EnableRobot' 'dobot_msgs_v4/srv/EnableRobot' || return $?
  local status
  status=$(timeout 8 ros2 topic echo /dobot_msgs_v4/msg/RobotStatus --once 2>/dev/null || true)
  if grep -q 'is_enable: true' <<<"$status"; then
    echo '[成功] Nova2 已使能。'
  else
    echo '[警告] 服务已返回，但 RobotStatus 尚未显示 is_enable: true。'
    return 5
  fi
}

disable_robot() {
  source_env
  local cycle="$VISION/results/realtime_runs/workflow_cycle.json"
  local scan_pending=0
  local prompt='取消机械臂使能，请先确认负载安全。'
  if [[ -f "$cycle" ]] && grep -q '"scan_unlock_pending"' "$cycle"; then
    scan_pending=1
    prompt+=' 已回位，取消使能并确认停稳后将复核解除本次扫描锁。'
  fi
  if ! confirm_robot_action DISABLE "$prompt"; then
    echo '已取消，未发送取消使能命令。'
    return 2
  fi
  echo '正在调用 DisableRobot...'
  robot_service '/dobot_bringup_ros2/srv/DisableRobot' 'dobot_msgs_v4/srv/DisableRobot' || return $?
  local status
  status=$(timeout 8 ros2 topic echo /dobot_msgs_v4/msg/RobotStatus --once 2>/dev/null || true)
  if grep -q 'is_enable: false' <<<"$status"; then
    echo '[成功] Nova2 已取消使能。'
    if [[ "$scan_pending" == 1 ]]; then
      python3 "$TOOLS/scan_home.py" disable || return 6
    fi
  else
    echo '[警告] 服务已返回，但 RobotStatus 尚未显示 is_enable: false。'
    return 5
  fi
}

disconnect_arm() {
  source_env
  confirm_robot_action DISCONNECT "请先取消使能并停稳。仅断开机械臂驱动和空闲轨迹适配器，不改变使能和底盘连接。" || return 2
  python3 "$TOOLS/disconnect_arm.py"
}

has_exact() {
  python3 "$TOOLS/charge_workflow_state.py" has "$1"
}

pid_for() {
  python3 "$TOOLS/charge_workflow_state.py" pids "$1" | head -n 1
}

stop_pattern() {
  python3 "$TOOLS/charge_workflow_state.py" stop "$1"
}

stop_planners() {
  python3 "$TOOLS/charge_workflow_state.py" stop-group \
    "$TOOLS/plan_camera_pre_align_nearest_ik.py" "$TOOLS/plan_charging_gun_prepose.py" || return 2
}

retract_insert_if_needed() {
  local step
  step=$(python3 "$TOOLS/charge_workflow_state.py" home-check) || return 2
  if [[ "$step" == manual ]]; then
    echo '[回位选择] 插入未完成；请先insert-back，或确认已完全拔枪后手动home。'
    echo '只有确认枪头已完全退出充电口、直接回位不会牵拉或碰撞时，才能跳过自动回退。'
    [[ -t 0 ]] || { echo '[取消] 手动home需要交互终端。'; return 2; }
    local manual_answer
    read -r -p '输入 HOME 直接执行正常回位（不会先拔枪）；其他输入取消：' manual_answer || return 2
    [[ "$manual_answer" == HOME ]] || { echo '[取消] 未发送回位命令。'; return 2; }
    MANUAL_HOME_OVERRIDE=1
    echo '[手动home] 已确认跳过自动回退，继续正常回位。'
    return 0
  elif [[ "$step" == clear ]]; then
    return 0
  elif [[ "$step" == retreat ]]; then
    # With the launcher already present, let Retreat check the live action
    # directly. Without a launcher, retain the existing discovery/start path.
    if ! has_exact 'ros2 launch dobot_moveit dobot_joint.launch.py'; then
      ensure_insert_action || return 2
    fi
    echo '[回位前置] 检测到上一次 insert-go 已成功，先反向退回插入轨迹。'
    python3 "$TOOLS/retract_inserted.py" || { echo '[回位中止] 插入轨迹退回失败，未执行正常home。'; return 2; }
  else
    echo '[回位中止] 无法确定退枪状态。'; return 2
  fi
}

ensure_insert_action() {
  if timeout 5 ros2 action list 2>/dev/null | grep -q '^/nova2_group_controller/follow_joint_trajectory$'; then
    return 0
  fi
  echo '[回位前置] 插入回退所需的轨迹服务未运行，启动执行适配器。'
  CHARGE_ROBOT_HEADLESS=1 start_component executor '3b 轨迹执行适配器'     'ros2 launch dobot_moveit dobot_joint.launch.py'     'source /home/nvidia/nova2_tools/nova2_env.sh; ros2 launch dobot_moveit dobot_joint.launch.py' || return 2
  local i
  for i in $(seq 1 20); do
    if timeout 3 ros2 action list 2>/dev/null | grep -q '^/nova2_group_controller/follow_joint_trajectory$'; then return 0; fi
    sleep 1
  done
  echo '[回位中止] 轨迹执行服务启动后仍不可用。' >&2
  return 2
}

home_robot() {
  MANUAL_HOME_OVERRIDE=0
  source_env
  if [[ "$#" == 1 && "$1" == --panel-home ]]; then
    python3 "$BASE/charging_navigation/arm_approval.py" || return 2
    echo '[面板 Home] 已核对本轮确认，准备检查退枪记录。'
  elif [[ "$#" == 0 ]]; then
    confirm_robot_action HOME "可能先沿原轴退枪，再回初始姿态。请确认已断电、解锁，退回路径安全。若有固定扫描锁，仅在回位停稳且未使能后复核解除。" || { echo "[已取消] 未发送回位命令。"; return 2; }
  else
    echo '[拒绝] Home 参数不符。'; return 2
  fi
  retract_insert_if_needed || return 2
  stop_camera_stage stop-if-idle || return 2
  stop_v3_stage stop-if-idle || return 2
  stop_planners || return 2
  python3 "$TOOLS/charge_workflow_state.py" transition homing || return 2
  if python3 "$TOOLS/return_to_initial_pose.py"; then
    if [[ "${MANUAL_HOME_OVERRIDE:-0}" == 1 ]]; then
      python3 - "$VISION/results/realtime_runs/latest_insertion_execution_feedback.json" <<'PYMANUAL'
import json,sys,time,pathlib
p=pathlib.Path(sys.argv[1]);d=json.loads(p.read_text())
d.update(retracted=True,retraction_method='operator_confirmed_clear_then_verified_home',manual_home_at=time.time())
t=p.with_suffix('.tmp');t.write_text(json.dumps(d,ensure_ascii=False,indent=2));t.replace(p)
PYMANUAL
    fi
    python3 "$TOOLS/charge_workflow_state.py" transition home_ready || return 2
    echo '[回位完成] 已确认实际到位。'
    if [[ "$MANUAL_HOME_OVERRIDE" == 0 && "${ROS_DOMAIN_ID:-}" == 67 && "${ROS_LOCALHOST_ONLY:-}" == 1 ]]; then
      python3 "$TOOLS/scan_home.py" home || return 6
    fi
  else
    echo '[回位未完成] 请检查机械臂状态，未标记回位成功。'
    return 2
  fi
}

set_home_robot() {
  source_env
  if ! has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py'; then
    echo '错误：真实 Nova2 bringup 未运行，请先执行 charge_robot start。'
    return 2
  fi
  if ! confirm_robot_action SET_HOME "将当前机械臂关节姿态保存为新的初始姿态（不发送运动命令）"; then
    echo '已取消，未修改初始姿态。'
    return 2
  fi
  local tmp="/tmp/charge_robot_getangle.$$"
  trap 'rm -f "$tmp"' RETURN
  if ! timeout 10 ros2 service call /dobot_bringup_ros2/srv/GetAngle dobot_msgs_v4/srv/GetAngle '{}' >"$tmp" 2>&1; then
    echo '读取当前关节姿态失败，未修改初始姿态。' >&2
    cat "$tmp" >&2
    return 2
  fi
  python3 - "$tmp" /home/nvidia/nova2_tools/initial_arm_pose.yaml <<'PY2'
import math,re,shutil,sys
from datetime import datetime
from pathlib import Path
src=Path(sys.argv[1]); dst=Path(sys.argv[2]); text=src.read_text(errors='replace')
match=re.search(r"robot_return\s*=\s*'\{([^}]*)\}'",text)
if not match:
    raise SystemExit('GetAngle响应中没有robot_return')
try:
    deg=[float(x) for x in match.group(1).split(',')]
except ValueError as exc:
    raise SystemExit(f'GetAngle数值解析失败: {exc}')
if len(deg)!=6 or not all(math.isfinite(x) for x in deg):
    raise SystemExit(f'GetAngle返回不是6个有限关节角: {deg}')
backup=dst.with_name(dst.name+'.bak_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
shutil.copy2(dst,backup)
rad=[math.radians(x) for x in deg]
out='''# Nova2 charging robot fixed startup pose
# Captured from live GetAngle by charge_robot set-home
# Units: radians
initial_arm_pose:
'''+''.join(f'  joint{i}: {v:.15f}\n' for i,v in enumerate(rad,1))
dst.write_text(out)
print('当前姿态已保存为新的初始姿态。')
print('关节角(度): '+', '.join(f'{x:.4f}' for x in deg))
print('备份: '+str(backup))
print('文件: '+str(dst))
PY2
}

# Only time preparation. Do not include the operator's confirmation or motion.
timed_stage() {
  local label="$1" start end rc=0
  read -r start _ </proc/uptime
  shift
  "$@" || rc=$?
  if [[ "$test_env_loaded" == 1 ]]; then
    read -r end _ </proc/uptime
    local ms=$(( (10#${end/./} - 10#${start/./}) * 10 ))
    printf '[准备耗时] %s %d ms (rc=%d)\n' "$label" "$ms" "$rc"
    if [[ -n "$workflow_logdir" ]]; then
      printf '%s\t%s\t%d\t%d\n' "$EPOCHREALTIME" "$label" "$ms" "$rc" >>"$workflow_logdir/preparation.tsv" || :
    fi
  fi
  return "$rc"
}

finish_gun_stage() {
  # No new camera owner after V3. Still wait for both processes to exit.
  if [[ "$test_env_loaded" == 1 ]]; then
    stop_v3_stage stop-group || return 2
  else
    stop_v3_stage || return 2
  fi
  stop_planners || return 2
  python3 "$TOOLS/charge_workflow_state.py" transition completed || return 2
  echo '[枪头预备位完成] 已关闭V3及规划节点。插入尚未规划或执行。'
}

open_terminal() {
  local key="$1" title="$2" cmd="$3"
  if [[ "${CHARGE_ROBOT_HEADLESS:-0}" == 1 ]]; then
    if [[ -z "$workflow_logdir" ]]; then
      local root="$VISION/results/realtime_runs/workflow_logs"
      mkdir -p "$root" || return 2
      workflow_logdir=$(mktemp -d "$root/launch.XXXXXXXX") || return 2
    fi
    workflow_log_index=$((workflow_log_index+1))
    local name="${workflow_log_index}-$key.log"
    : >"$workflow_logdir/$name" || return 2
    printf '[组件日志] %s/%s\n' "${workflow_logdir##*/}" "$name"
    # Background bash ignores SIGINT. Restore it for the two camera owners
    # so their Python cleanup runs on the first stop request.
    local shell_flag=-lc
    if [[ "$test_env_loaded" == 1 ]]; then
      case "$key" in
        icp) cmd="exec env --default-signal=INT $cmd"
          if [[ -n "${CHARGE_VIEW_INVOCATION:-}" ]]; then shell_flag=-c; fi ;;
        pnp_v3) cmd="exec env --default-signal=INT OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 $cmd" ;;
        bridge|pnp_v3_bridge|camera_plan|gun_plan)
          # test already sourced the same ROS setup. Keep the exported domain
          # and interpreter instead of running the login profile a second time.
          cmd=${cmd#"source $TOOLS/nova2_env.sh; "}
          shell_flag=-c ;;
      esac
    fi
    nohup bash "$shell_flag" "exec 9>&-; set -e; $cmd" >>"$workflow_logdir/$name" 2>&1 </dev/null &
    if [[ "$key" == icp && -n "${CHARGE_VIEW_INVOCATION:-}" ]]; then view_icp=$!; fi
  else
    gnome-terminal 9>&- --title="$title" -- bash -lc "$cmd; echo; echo '[窗口保持打开，Ctrl+C 可停止本模块]'; exec bash" >/dev/null 2>&1 &
  fi
}

start_component() {
  local key="$1" title="$2" needle="$3" cmd="$4"
  if has_exact "$needle"; then
    if [[ "$key" == icp && "$cmd" == *" --test-vision" ]]; then
      echo '[拒绝] 相机进程仍占用，不能确认本轮视觉版本。'
      return 2
    fi
    echo "[已运行] $title"
  else
    echo "[启动] $title"
    open_terminal "$key" "$title" "$cmd"
  fi
}

start_bringup() {
  start_component real '1 真实Nova2连接' \
    '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py' \
    '/home/nvidia/nova2_tools/start_bringup.sh'
}

start_all() {
  echo '=== 启动 Nova2 充电视觉工作流 ==='
  source_env
  python3 "$TOOLS/charge_workflow_state.py" assert-idle || return 2
  # A new start is an explicit new cycle. Release either camera owner first.
  local cleanup=stop-vision
  if [[ "${CHARGE_ROBOT_FAST_TEST:-0}" == 1 ]]; then cleanup=stop-before-test; fi
  stop_camera_stage "$cleanup" || return 2
  stop_v3_stage "$cleanup" || return 2
  stop_planners || return 2
  python3 "$TOOLS/charge_workflow_state.py" transition started || return 2

  if [[ "${2:-}" == --observe ]]; then
    has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py' || return 2
  else
    start_bringup || return 2
  fi

  echo "[提示] start仅启动环境；回初始姿态请单独执行 charge_robot home。"

  # Official Nova2 URDF + real joint states -> TF.
  start_component model '2 Nova2官方模型与TF' \
    '/home/nvidia/nova2_tools/nova2_real_model.launch.py' \
    '/home/nvidia/nova2_tools/start_nova2_real_model.sh' || return 2

  # Official Nova2 MoveIt planning-only server.
  start_component moveit '3 Nova2 MoveIt纯规划' \
    'ros2 launch nova2_moveit move_group.launch.py allow_trajectory_execution:=false' \
    'source /home/nvidia/nova2_tools/nova2_env.sh; ros2 launch nova2_moveit move_group.launch.py allow_trajectory_execution:=false' || return 2

  start_component executor '3b 轨迹执行适配器' \
    'ros2 launch dobot_moveit dobot_joint.launch.py' \
    'source /home/nvidia/nova2_tools/nova2_env.sh; ros2 launch dobot_moveit dobot_joint.launch.py' || return 2

  # Keep the same script path for startup, status and camera handoff.
  local icp_cmd='python3 /home/nvidia/charging_socket_vision/realtime_socket_pose.py --no-display'
  if [[ "${1:-}" == --test-vision ]]; then
    icp_cmd="OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 $icp_cmd --test-vision"
  fi
  start_component icp '4 实时ICP相机' \
    '/home/nvidia/charging_socket_vision/realtime_socket_pose.py' \
    "$icp_cmd" || return 2
  # The observation child reads the camera evidence and the controller itself.
  if [[ "${2:-}" == --observe ]]; then return 0; fi

  start_pose_bridge || return 2

  if [[ "${1:-}" != --test-vision ]]; then
    start_component rviz '6 RViz可视化' 'rviz2 -d /home/nvidia/nova2_tools/nova2_icp.rviz' \
      'source /home/nvidia/nova2_tools/nova2_env.sh; rviz2 -d /home/nvidia/nova2_tools/nova2_icp.rviz' || return 2
  fi

  echo
  echo '启动请求已提交；各组件正在并行初始化。执行 cam-plan 时检查所需条件：'
  echo '  charge_robot cam-plan'
}

start_pose_bridge() {
  start_component bridge '5 在线位姿与点云桥接' \
    '/home/nvidia/charging_socket_vision/icp_cloud_bridge.py' \
    'source /home/nvidia/nova2_tools/nova2_env.sh; python3 /home/nvidia/charging_socket_vision/icp_cloud_bridge.py'
}

clear_pending() {
  stop_planners || return 2
  rm -f "$VISION/results/realtime_runs/pending_trajectory.json" \
    "$VISION/results/realtime_runs/pending_camera_trajectory.json" \
    "$VISION/results/realtime_runs/pending_gun_trajectory.json"
}

insert_plan() {
  clear_pending || return 2
  rm -f "$VISION/results/realtime_runs/pending_insertion_trajectory.json" || return 2
  echo '=== 75mm轴向笛卡尔直线规划（不执行） ==='
  source_env
  python3 "$TOOLS/plan_insertion_cartesian.py" || return 2
  if [[ "${CHARGE_SCAN_TEST:-}" == 1 ]]; then
    echo '[完成] 已保存直线插入轨迹，即将在面板请求确认。'
  else
    echo '[完成] 已保存直线插入轨迹；下一步执行 charge_robot insert-go。'
  fi
}

insert_go() {
  echo '=== 一次性轴向插入执行（带反馈取消） ==='
  source_env
  if ! has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py'; then
    echo '[拒绝] 真实Nova2 bringup未运行。'; return 2
  fi
  if [[ ! -s "$VISION/results/realtime_runs/pending_insertion_trajectory.json" ]]; then
    echo '[拒绝] 没有插入轨迹，请先执行 charge_robot insert-plan。'; return 2
  fi
  python3 "$TOOLS/insert_execute.py"
}

gun_prepose_plan() {
  clear_pending || return 2
  python3 "$TOOLS/workflow_progress.py" begin gun || return 2
  echo '=== 充电枪预备位姿纯规划（不执行） ==='
  source_env
  if ! python3 "$TOOLS/charge_startup_checks.py" stage gun --timeout 30; then
    python3 "$TOOLS/workflow_progress.py" fail '枪头阶段所需组件未就绪，请检查V3、桥接和MoveIt'
    return 2
  fi
  echo '等待V3多帧稳定后冻结代表测量；相机继续测量。'
  if ! python3 /home/nvidia/nova2_tools/freeze_pnp_v3_target.py; then
    python3 "$TOOLS/workflow_progress.py" fail 'V3稳定取值失败；保持静止，确认V3有效后重新 gun-plan'
    echo '[未生成轨迹] 请重新 gun-plan，本次不能 execute。'
    return 2
  fi
  # Planner startup grace must begin after component startup and sampling.
  python3 "$TOOLS/workflow_progress.py" begin gun || return 2
  local old
  old=$(pid_for '/home/nvidia/nova2_tools/plan_charging_gun_prepose.py' || true)
  if [[ -n "$old" ]]; then kill -TERM "$old" 2>/dev/null || true; sleep 2; fi
  echo '使用冻结的最新RGB PnP V3目标，按50mm预备距离规划枪头...'
  open_terminal gun_plan '充电枪预备位姿纯规划' 'source /home/nvidia/nova2_tools/nova2_env.sh; python3 /home/nvidia/nova2_tools/plan_charging_gun_prepose.py' || return 2
  echo '[等待] 正在规划，成功保存轨迹后本命令才会返回。'
  python3 "$TOOLS/workflow_progress.py" wait gun || return 2
}

stop_v3_stage() {
  local patterns=("$PNP_V3/run_live.py" "$PNP_V3_BRIDGE")
  python3 "$TOOLS/charge_workflow_state.py" "${1:-stop-vision}" "${patterns[@]}" || return 2
}

start_v3_stage() {
  echo '=== 切换到RGB PnP V3纯图像位姿阶段 ==='
  local stale="$PNP_V3/live_results/latest_pose_readonly.json"
  python3 - "$stale" <<'PY' || { echo '[停止] 无法清除上次V3结果。'; return 2; }
import json, pathlib, sys, time
p=pathlib.Path(sys.argv[1]); p.parent.mkdir(parents=True,exist_ok=True)
p.write_text(json.dumps({'pose_valid':False,'planning_ready':False,'T_camera_from_socket':None,
                         'reason':'awaiting_rgb_pnp_v3_restart','write_time_host':time.time()},indent=2))
PY
  start_component pnp_v3 '7 RGB PnP V3纯图像位姿（无显示）' "$PNP_V3/run_live.py --no-display" \
    "python3 -u $PNP_V3/run_live.py --no-display" || return 2
  start_component pnp_v3_bridge '8 RGB PnP V3位姿桥接' "$PNP_V3_BRIDGE" \
    "source $TOOLS/nova2_env.sh; python3 $PNP_V3_BRIDGE" || return 2
  if [[ "${CHARGE_SCAN_TEST:-}" == 1 ]]; then
    echo '[面板 test] 等待 V3 新测量，自动规划枪头预备位。'
  else
    echo '等待V3产生新鲜有效测量后，执行 charge_robot gun-plan。'
  fi
}

status() {
  echo '=== Nova2充电工作流状态 ==='
  source_env
  printf '%-16s %s\n' '真实连接' "$(has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py' && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' 'Nova2模型TF' "$(has_exact '/home/nvidia/nova2_tools/nova2_real_model.launch.py' && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' 'MoveIt纯规划' "$(has_exact 'ros2 launch nova2_moveit move_group.launch.py allow_trajectory_execution:=false' && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' '实时ICP' "$(has_exact '/home/nvidia/charging_socket_vision/realtime_socket_pose.py' && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' 'RGB PnP V3' "$(has_exact "$PNP_V3/run_live.py --no-display" && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' '点云桥接' "$(has_exact '/home/nvidia/charging_socket_vision/icp_cloud_bridge.py' && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' 'V3位姿桥接' "$(has_exact "$PNP_V3_BRIDGE" && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' 'RViz' "$(has_exact 'rviz2 -d /home/nvidia/nova2_tools/nova2_icp.rviz' && echo RUNNING || echo STOPPED)"
  printf '%-16s %s\n' '一键规划节点' "$(has_exact '/home/nvidia/nova2_tools/plan_camera_pre_align_nearest_ik.py' && echo RUNNING || echo STOPPED)"

  local robot_status
  robot_status=$(timeout 8 ros2 topic echo /dobot_msgs_v4/msg/RobotStatus --once 2>/dev/null || true)
  if grep -q 'is_enable: true' <<<"$robot_status"; then
    echo '机械臂使能      ENABLED'
  elif grep -q 'is_enable: false' <<<"$robot_status"; then
    echo '机械臂使能      DISABLED'
  else
    echo '机械臂使能      UNKNOWN（未连接或无状态消息）'
  fi

  echo
  echo '最近视觉结果：'
  python3 - "$PNP_V3/live_results/latest_pose_readonly.json" <<'PY'
import json,sys,time
try:
 d=json.load(open(sys.argv[1])); stamp=d.get('measurement_time_host')
 age=None if stamp is None else time.time()-float(stamp)
 print(f"  source=RGB-PnP-V3 valid={d.get('pose_valid')} age_s={None if age is None else round(age,3)} reason={d.get('reason')}")
except Exception as e: print('  RGB PnP V3暂无结果:',e)
PY
  if command -v ros2 >/dev/null 2>&1; then
    echo
    echo '目标话题：'
    timeout 4 ros2 topic echo /charging_port_target --once 2>/dev/null | sed -n '1,12p' || echo '  暂无目标消息'
  fi
}

  replan() {
  if [[ "${CHARGE_SCAN_TEST:-}" == 1 ]]; then
    local -x OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  fi
  clear_pending || return 2
  python3 "$TOOLS/workflow_progress.py" begin camera || return 2
  echo '=== cam-plan前置就绪等待（不执行运动） ==='
  source_env
  if ! python3 "$TOOLS/charge_startup_checks.py" stage camera --timeout "${CHARGE_ROBOT_CAMERA_READY_TIMEOUT_S:-60}"; then
    python3 "$TOOLS/workflow_progress.py" fail 'cam-plan前置条件超时：请查看上方尚未就绪的数据或接口；未启动规划'
    return 2
  fi
  echo '[开始cam-plan] 前置条件通过，核对 ICP 测量并进行纯规划。'
  # Do not count parallel startup time as planner startup time.
  python3 "$TOOLS/workflow_progress.py" begin camera || return 2
  local old
  old=$(pid_for '/home/nvidia/nova2_tools/plan_camera_pre_align_nearest_ik.py' || true)
  if [[ -n "$old" ]]; then kill -TERM "$old" 2>/dev/null || true; sleep 2; fi
  local request
  request=$(python3 /home/nvidia/nova2_tools/plan_flow_guard.py begin) || return 2
  echo "本次 cam-plan 请求: $request；规划完成前禁止使用旧轨迹。"
  open_terminal camera_plan '摄像头预备位姿纯规划' "source /home/nvidia/nova2_tools/nova2_env.sh; CHARGE_PLAN_REQUEST='$request' CHARGE_TEST_ICP='$test_env_loaded' python3 /home/nvidia/nova2_tools/plan_camera_pre_align_nearest_ik.py" || return 2
  echo '[等待] 正在规划并检查执行资格...'
  local rc=0
  python3 "$TOOLS/workflow_progress.py" wait camera || rc=$?
  if [[ "$rc" == 75 && "${CHARGE_SCAN_TEST:-}" == 1 && "${1:-}" != --after-view ]]; then
    # The planner saw repeated losses at Home before creating any trajectory.
    PYTHONUNBUFFERED=1 python3 "$TOOLS/view_trial.py" --recover-home "$request" || return 2
    replan --after-view
    return $?
  fi
  [[ "$rc" == 0 ]] || return 2
}

finish_cam_plan() {
  local request_file="$VISION/results/realtime_runs/latest_camera_plan_request.json"
  python3 - "$request_file" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
if d.get('status')!='complete' or d.get('stage')!='camera' or not d.get('plan_id'):
    raise SystemExit('最近cam-plan请求未成功完成；不切换到RGB PnP V3')
print(d.get('plan_id',''))
PY
}

stop_camera_stage() {
  local patterns=(
    '/home/nvidia/nova2_tools/plan_camera_pre_align_nearest_ik.py'
    '/home/nvidia/charging_socket_vision/icp_cloud_bridge.py'
    '/home/nvidia/charging_socket_vision/realtime_socket_pose.py'
  )
  python3 "$TOOLS/charge_workflow_state.py" "${1:-stop-vision}" "${patterns[@]}" || return 2
}

preflight_execute() {
  if [[ ! -s "$VISION/results/realtime_runs/pending_trajectory.json" ]]; then
    python3 "$TOOLS/workflow_progress.py" missing
    return 2
  fi
  if [[ "${CHARGE_ROBOT_FAST_TEST:-0}" == 1 ]]; then
    source_env
    echo '[快速test] 统一检查机器人状态、轨迹和真实起点。'
  else
  python3 /home/nvidia/nova2_tools/plan_flow_guard.py status || return 2
  echo '=== 真实预对准执行预检（当前不会发送运动命令） ==='
  source_env
  local errors=0
  if ! has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py'; then echo '[失败] 真实bringup未运行'; errors=$((errors+1)); else echo '[通过] 真实bringup运行中'; fi
  local status
  status=$(timeout 8 ros2 topic echo /dobot_msgs_v4/msg/RobotStatus --once 2>/dev/null || true)
  if grep -q 'is_connected: true' <<<"$status"; then echo '[通过] 机械臂已连接'; else echo '[失败] 机械臂未连接'; errors=$((errors+1)); fi
  if grep -q 'is_enable: true' <<<"$status"; then echo '[通过] 机械臂已使能'; else echo '[提示] 机械臂当前未使能'; fi
  local mode error target
  mode=$(timeout 8 ros2 service call /dobot_bringup_ros2/srv/RobotMode dobot_msgs_v4/srv/RobotMode '{}' 2>/dev/null || true)
  error=$(timeout 8 ros2 service call /dobot_bringup_ros2/srv/GetErrorID dobot_msgs_v4/srv/GetErrorID '{}' 2>/dev/null || true)
  echo "RobotMode: $(grep -E 'robot_return|res:' <<<"$mode" | tr '\\n' ' ')"
  echo "GetErrorID: $(grep -E 'robot_return|res:' <<<"$error" | tr '\\n' ' ')"
  if grep -q "robot_return='{\[\]}'" <<<"$error"; then echo '[通过] 无报警'; else echo '[失败] 存在报警或无法读取报警'; errors=$((errors+1)); fi
  echo '[通过] 轨迹及其保存的目标已校验；执行器还会核对实际起点。'
  echo '[提示] 执行依据是已保存且校验通过的轨迹；规划预览节点无需保持运行。'
  echo
  echo '[执行链路] 使用已存在的 FollowJointTrajectory -> Dobot ServoJ 适配器。'
  echo '[执行前确认] 只有在交互终端按 Enter 确认后才会发送当前待执行轨迹。'
  echo "预检错误数: $errors"
  if [[ "$errors" -ne 0 ]]; then
    return 2
  fi
  echo
  echo '[安全确认] 预检通过，下面将执行最近一次 cam-plan 或 gun-plan 保存的轨迹。'
  echo '[安全确认] 执行器会显示阶段；按 Enter 执行，输入其他内容取消。'
  fi
  local pending_stage pending_plan_id pending_request_id
  read -r pending_stage pending_plan_id pending_request_id < <(python3 - "$VISION/results/realtime_runs/pending_trajectory.json" <<'PY'
import json,sys
data=json.load(open(sys.argv[1])); print(data.get('stage',''),data.get('plan_id',''),data.get('request_id',''))
PY
  ) || return 2
  if [[ "$pending_stage" == camera ]]; then
    local latest_plan_id
    latest_plan_id=$(finish_cam_plan) || { echo '[拒绝] 最近cam-plan未完成；不执行相机轨迹。'; return 2; }
    if [[ "$pending_plan_id" != "$latest_plan_id" ]]; then
      echo '[拒绝] 待执行轨迹不属于最近cam-plan；不发送运动命令。'
      return 2
    fi
  fi
  # replan's local thread limits end before this new interpreter starts.
  local -a executor_env=()
  if [[ "${CHARGE_SCAN_TEST:-}" == 1 ]]; then
    executor_env=(env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1)
  fi
  if ! "${executor_env[@]}" python3 /home/nvidia/nova2_tools/execute_pending_trajectory.py; then
    echo '[停止] 轨迹未成功执行；不切换视觉阶段。'
    return 2
  fi
  if [[ "$pending_stage" == camera ]]; then
    local cam_plan_id
    cam_plan_id=$(finish_cam_plan) || { echo '[停止] cam-plan请求状态不匹配；不启动V3。'; return 2; }
    if [[ "$pending_request_id" != "$(python3 -c "import json; print(json.load(open('$VISION/results/realtime_runs/latest_camera_plan_request.json')).get('request_id',''))")" ]]; then
      echo '[停止] 执行轨迹请求ID与当前cam-plan不匹配；不切换V3。'; return 2
    fi
    echo "cam-plan轨迹已成功执行，plan_id=$cam_plan_id；关闭ICP/规划栈并切换纯图像测量。"
    if [[ "$test_env_loaded" == 1 ]]; then
      timed_stage '相机交接' stop_camera_stage release-camera || return 2
    else
      stop_camera_stage || return 2
    fi
    timed_stage '启动V3与桥接' start_v3_stage || return 2
  elif [[ "$pending_stage" == gun ]]; then
    timed_stage '关闭V3与规划节点' finish_gun_stage || return 2
  fi
}

stop_stack() {
  clear_pending || return 2
  echo '=== 关闭视觉、规划与 RViz。此命令不是机械臂急停。 ==='
  local patterns=(
    '/home/nvidia/nova2_tools/plan_camera_pre_align_nearest_ik.py'
    '/home/nvidia/charging_socket_vision/icp_cloud_bridge.py'
    '/home/nvidia/charging_socket_vision/realtime_socket_pose.py'
    "$PNP_V3/run_live.py"
    "$PNP_V3_BRIDGE"
    'rviz2 -d /home/nvidia/nova2_tools/nova2_icp.rviz'
    '/home/nvidia/nova2_tools/nova2_real_model.launch.py'
    'ros2 launch nova2_moveit move_group.launch.py allow_trajectory_execution:=false'
  )
  python3 "$TOOLS/charge_workflow_state.py" stop-stack "${patterns[@]}" || return 2
  echo '已停止视觉、规划、模型TF和RViz。普通 stop 保留机械臂连接和轨迹适配器。'
  if [[ "${1:-}" == '--real' ]]; then
    echo '停止真实bringup...'
    while read -r p; do [[ -n "$p" ]] && kill -TERM "$p" 2>/dev/null || true; done < <(ps -eo pid=,args= | awk 'index($0,"/opt/ros/humble/bin/ros2 launch dobot_bringup_v4")>0 {print $1}')
    while read -r p; do [[ -n "$p" ]] && kill -TERM "$p" 2>/dev/null || true; done < <(ps -eo pid=,args= | awk 'index($0,"/home/nvidia/nova2_ros2_ws/install/dobot_bringup_v4/lib")>0 {print $1}')
    echo '真实bringup已请求停止。'
  fi
}


# Panel-only camera owner. Only a locked --scan-test may hand it to pre-alignment.
release_observer() {
  stop_camera_stage release-camera || return 2
  # A terminal close can race the background bash -> camera exec.
  if [[ -n "${view_icp:-}" && -d "/proc/$view_icp" ]]; then
    sleep .15
    stop_camera_stage release-camera || return 2
    [[ ! -d "/proc/$view_icp" ]] || return 2
  fi
}

finish_observation() {
  local rc=$?
  trap - EXIT
  trap '' HUP INT TERM
  if release_observer; then
    echo '[观察结束] 已释放相机。不会自动回位，请现场确认机械臂状态。'
  else
    echo '[观察异常] 未确认相机已退出。请核实现场，勿启动其他流程。'
    rc=2
  fi
  exit "$rc"
}

observe_once() {
  local check=--check mode=--single
  if [[ "${1:-}" == --scan-test ]]; then check=--check-test; mode=--for-test; fi
  [[ -t 0 && -n "${CHARGE_VIEW_INVOCATION:-}" && -n "${CHARGE_VIEW_BASE:-}" ]] || {
    echo '[拒绝] 固定扫描需要面板本轮停车凭证及现场终端。'; return 2; }
  has_exact '/opt/ros/humble/bin/ros2 launch dobot_bringup_v4 dobot_bringup_ros2.launch.py' || {
    echo '[拒绝] 请先在面板核实现场连接。'; return 2; }
  python3 "$TOOLS/view_trial.py" "$check" || return 2
  view_icp=
  export CHARGE_VIEW_FIXED_SCAN=1
  echo '[固定扫描] 原位稳定锁定就不换位。未锁定或反复丢锁且确认取景方向时，最多一段，沿镜头前移 50～130 毫米，优先靠近。'
  if [[ "$mode" == --for-test ]]; then
    echo '[面板 test] 口沿不全可用触点和深度粗找口。最多自动观察一次，ICP 锁定后按序预对准和枪头预备。插入单独确认。'
  else
    echo '[固定扫描] 核对方向（左前、正前或右前）和路线后，按提示输入 S 加前移毫米数，直接回车取消。停稳后重做 ICP。'
  fi
  trap finish_observation EXIT
  trap 'exit 129' HUP
  trap 'exit 130' INT
  trap 'exit 143' TERM
  CHARGE_VIEW_SCAN_MODE="$mode" start_all --test-vision --observe || return 2
  PYTHONUNBUFFERED=1 python3 "$TOOLS/view_trial.py" "$mode" || return $?
  [[ "$mode" == --for-test ]] || return 0
  export CHARGE_SCAN_TEST=1
  # The panel draws from the camera directly. The RViz-only bridge would
  # compete with readiness and planning for GetPose on this same driver.
  continue_cycle
}

run_cycle() {
  echo '=== 一轮充电预对接与插入：自动规划与切换，每段运动单独按 Enter 确认 ==='
  timed_stage '启动组件' start_all "$@" || return 2
  continue_cycle
}

continue_cycle() {
  timed_stage '相机就绪与预对准规划' replan || return 2
  preflight_execute || return 2
  # preflight_execute has released the ICP camera and handed off to V3.
  if [[ "${CHARGE_SCAN_TEST:-}" == 1 ]]; then trap - EXIT HUP INT TERM; fi
  timed_stage 'V3就绪、取值与枪头规划' gun_prepose_plan || return 2
  preflight_execute || return 2
  timed_stage '插入规划与验收' insert_plan || { echo '[本轮停止] 插入规划失败，未执行插入。'; return 2; }
  insert_go || return 2
  echo '[本轮完成] 插入关节到位检查通过，未验证锁止或电气连接。'
}

# Serialize workflow commands; planners still run in their own terminals.
exec 9>"$PIDDIR/command.lock"
flock -n 9 || { echo '另一个charge_robot命令正在运行'; exit 2; }
unset CHARGE_SCAN_TEST CHARGE_VIEW_FIXED_SCAN
# Do not let spawned terminal processes retain the workflow lock.
case "${1:-help}" in
  insert-back) source_env; ensure_insert_action && python3 "$TOOLS/insert_back.py" ;;
  insert-back-check) source_env; python3 "$TOOLS/insert_back.py" --check ;;
  run) run_cycle ;;
  test)
    if [[ ( "${2:-}" == --observe || "${2:-}" == --scan-test ) && $# == 2 ]]; then
      source_env
      test_env_loaded=1
      CHARGE_ROBOT_HEADLESS=1 CHARGE_ROBOT_FAST_TEST=1 observe_once "$2"
      exit $?
    fi
    if [[ $# != 1 || -n "${CHARGE_VIEW_INVOCATION:-}" || -n "${CHARGE_VIEW_BASE:-}" ]]; then
      echo '[拒绝] test 参数或观察会话不符，不会切换流程。'; exit 2
    fi
    echo '[test 1218 · 面板相机] ICP 至少 6 次测量、跨度 0.7 秒。保留当前帧深度复核，不自动启动 RViz，每段运动仍需按 Enter 确认。'
    # Load once at top level so errexit also applies inside sourced setup files.
    source_env
    test_env_loaded=1
    CHARGE_ROBOT_HEADLESS=1 CHARGE_ROBOT_FAST_TEST=1 run_cycle --test-vision ;;
  bringup) start_bringup ;;
  disconnect) disconnect_arm ;;
  start) start_all ;;
  home) home_robot "${@:2}" ;;
  set-home|set_home) set_home_robot ;;
  status) status ;;
  enable) enable_robot ;;
  disable|disable-robot) disable_robot ;;
  cam-plan|replan|plan) replan ;;
  gun-plan|gun-prepose) gun_prepose_plan ;;
  insert-plan) insert_plan ;;
  insert-go) insert_go ;;
  v3-start) start_v3_stage ;;
  execute) preflight_execute ;;
  stop) stop_stack ;;
  stop-all) stop_stack --real ;;
  *)
    echo '用法：'
    echo '  charge_robot insert-back  沿原插入轴线退回插入前预备位（Enter确认）'
    echo '  charge_robot run        启动并串联两阶段规划/执行，每段运动按 Enter 确认（不自动回位）'
    echo '  charge_robot test       单终端连续测试，不自动启动 RViz。后台日志写入 realtime_runs/workflow_logs（每段运动仍需 Enter）'
    echo '  charge_robot bringup    仅启动Nova2连接层（调用start_bringup.sh）'
    echo '  charge_robot disconnect 确认未使能且停稳后断开机械臂连接及空闲适配器'
    echo '  charge_robot start      启动环境（不回初始姿态）'
    echo '  charge_robot home       回初始姿态，停稳且未使能后复核解除固定扫描锁'
    echo '  charge_robot set-home  将当前姿态保存为新的初始姿态（不运动）'
    echo '  charge_robot status     查看状态和ICP质量'
    echo '  charge_robot enable     确认后使能真实 Nova2 机械臂'
    echo '  charge_robot disable    确认后取消使能真实 Nova2 机械臂'
    echo '  charge_robot cam-plan   规划摄像头预备位姿（纯规划）'
    echo '  charge_robot gun-plan   规划充电枪预备位姿（50mm，+Z对准充电口，+Y朝上）'
    echo '  charge_robot insert-plan 生成轴向插入候选深度（只规划）'
    echo '  charge_robot insert-go   执行一次性75mm总轴向插入（带反馈取消）'
    echo '  charge_robot execute    执行最近一次 cam-plan 或 gun-plan 轨迹（需确认）'
    echo '  charge_robot stop       停止视觉/规划/RViz，保留真实连接'
    echo '  charge_robot stop-all   停止全部，包括真实连接'
    ;;
esac
