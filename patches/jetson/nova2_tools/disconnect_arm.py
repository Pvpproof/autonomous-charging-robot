"""Release only the disabled Nova2 connection owned by this ROS environment."""
import os
from pathlib import Path
import signal
import sys
import time

from charge_workflow_state import matches, processes

ROS2 = '/opt/ros/humble/bin/ros2 launch '
INSTALL = '/home/nvidia/nova2_ros2_ws/install/'
PAIRS = {
    'driver': (ROS2+'dobot_bringup_v4 dobot_bringup_ros2.launch.py',
               INSTALL+'dobot_bringup_v4/lib/dobot_bringup_v4/dobot_bringup_v4_node'),
    'adapter': (ROS2+'dobot_moveit dobot_joint.launch.py',
                INSTALL+'dobot_moveit/lib/dobot_moveit/action_move_server'),
}
MOTION = ('execute_pending_trajectory', 'insert_execute', 'insert_back',
          'retract_inserted', 'return_to_initial_pose', 'demo_sequence', 'legacy_demo_sequence')


def check_owner(pid):
    p = Path('/proc')/str(pid)
    if p.stat().st_uid != os.getuid():
        raise RuntimeError('驱动不属于当前用户')
    env = dict(item.split(b'=', 1) for item in (p/'environ').read_bytes().split(b'\0') if b'=' in item)
    for name in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY'):
        if env.get(name.encode(), b'0') != os.environ.get(name, '0').encode():
            raise RuntimeError('机械臂连接不在当前 ROS 域，请在原环境操作')


def targets():
    table = processes(include_start=True)
    if any(matches(args, '/home/nvidia/nova2_tools/'+s+'.py')
           for _, args, _ in table.values() for s in MOTION):
        raise RuntimeError('仍有机械臂任务运行')
    result = {}
    for kind, (launch, executable) in PAIRS.items():
        parents = [p for p, (_, args, _) in table.items() if matches(args, launch)]
        nodes = [p for p, (_, args, _) in table.items()
                 if args and (args[0] == executable or matches(args, executable))]
        if not parents and not nodes:
            continue
        if len(parents) != 1 or len(nodes) != 1 or table[nodes[0]][0] != parents[0]:
            raise RuntimeError('无法唯一确认连接进程和所属启动器 '+kind)
        parent, child = parents[0], nodes[0]
        check_owner(parent)
        check_owner(child)
        result[kind] = (parent, child, table[child][2])
    if result and 'driver' not in result:
        raise RuntimeError('缺少驱动反馈，保留轨迹适配器')
    return result


def check_feedback(guard, adapter):
    if guard.error:
        raise RuntimeError(guard.error)
    guard.source.check()
    if len(guard.samples) < 4:
        raise RuntimeError('未收到连续的控制器反馈')
    frames = guard.samples[-4:]
    for row in frames:
        if row['EnableStatus'] != 0 or row['robot_mode'] != 4:
            raise RuntimeError('请先取消使能')
        if any(row[k] != 0 for k in ('RunningStatus', 'isRunQueuedCmd', 'DragStatus',
                                     'JogStatus', 'ErrorStatus', 'CollisionStates')):
            raise RuntimeError('控制器有活动任务或异常')
        if max(map(abs, row['qd_actual'])) > .1:
            raise RuntimeError('机械臂未停稳')
    if any(max(q)-min(q) > .02 for q in zip(*(r['q_actual'] for r in frames))):
        raise RuntimeError('关节位置不稳定')
    if adapter:
        guard.check_adapter()
        a = guard.adapter
        if a['busy'] or a['streaming'] or a['inflight'] or a['stop_latched'] or not a['quiescent']:
            raise RuntimeError('轨迹适配器未空闲')


def observe(node, adapter):
    import rclpy
    from insertion_safety import FeedbackGuard
    guard = FeedbackGuard(node)
    deadline = time.monotonic()+4
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if (len(guard.samples) >= 4 and (not adapter or guard.adapter is not None)
                and node.count_publishers('/dobot_bringup_ros2/msg/FeedInfo') == 1
                and node.count_publishers('/charge_robot/trajectory_adapter_status') == int(adapter)):
            check_feedback(guard, adapter)
            return guard
    raise RuntimeError(guard.error or guard.adapter_error or '反馈缺失或来源不唯一')


def release(kind, expected):
    import rclpy
    parent, child, _ = expected[kind]
    # Pin the child before the final identity and feedback check. Never escalate.
    fd = os.pidfd_open(child)
    node = rclpy.create_node('charge_robot_disconnect_check', enable_rosout=False, start_parameter_services=False)
    try:
        if targets() != expected:
            raise RuntimeError('连接进程已变化')
        observe(node, kind == 'adapter')
        signal.pidfd_send_signal(fd, signal.SIGINT)
    finally:
        os.close(fd)
        node.destroy_node()
    deadline = time.monotonic()+5
    while time.monotonic() < deadline:
        if all(not Path(f'/proc/{pid}').exists() for pid in (child, parent)):
            return
        time.sleep(.1)
    raise RuntimeError('未确认进程正常退出，未强制关闭 '+kind)


def main():
    current = targets()
    if not current:
        print('当前未运行机械臂连接层。')
        return
    import rclpy
    rclpy.init(args=[])
    try:
        if 'adapter' in current:
            release('adapter', current)
            del current['adapter']
        release('driver', current)
        if targets():
            raise RuntimeError('检测到新的连接，请现场核实')
        print('[完成] 机械臂驱动已退出。')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, KeyError) as error:
        print('[断开未确认]', error, file=sys.stderr)
        sys.exit(3)
