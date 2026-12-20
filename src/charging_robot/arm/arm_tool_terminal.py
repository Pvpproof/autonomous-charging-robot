#!/usr/bin/env python3
"""One operator-selected arm command. No chaining or automatic return."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from charging_robot.arm.arm_process_guard import DOMAIN, LOCALHOST, SETUP_ACTIONS, active_arm_tools, scan_arm_process_domains
from charging_robot.shared.json_file import write_json

ACTIONS = (*SETUP_ACTIONS, 'test', 'home')


def command(action):
    if action not in ACTIONS:
        raise ValueError('未知机械臂工具')
    configured=os.environ.get('CHARGING_DOCKING_COMMAND','').strip()
    executable=Path(configured).expanduser() if configured else Path.home()/'bin/charge_robot'
    return [str(executable), action]


def child_env(environment=None):
    env = dict(os.environ if environment is None else environment)
    for name in list(env):
        if name.startswith(('CHARGE_VIEW_', 'CHARGE_SCAN_')):
            del env[name]
    for name in ('CHARGE_TEST_ICP', 'CHARGE_PLAN_REQUEST',
                 'CHARGE_ROBOT_DEMO_AUTO', 'CHARGE_ROBOT_HOME_RECEIPT',
                 'CHARGE_ROBOT_HOME_REQUEST_ID', 'CHARGE_ROBOT_HOME_INVOCATION_ID',
                 'CHARGE_ROBOT_EXPECT_CYCLE_ID', 'CHARGE_ROBOT_EXPECT_INSERTION_PLAN_ID'):
        env.pop(name, None)
    env.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY=LOCALHOST)
    return env


def wait_for_bringup(env):
    # The launcher returns before the driver has connected. Observe a fresh status.
    result=subprocess.run(['/bin/bash','-c',
        'source "$HOME/nova2_tools/nova2_env.sh" && '
        'exec timeout 15 ros2 topic echo /dobot_msgs_v4/msg/RobotStatus '
        'dobot_msgs_v4/msg/RobotStatus --qos-reliability best_effort --once --filter "m.is_connected"'],
        env=env,stdout=subprocess.PIPE,text=True)
    if result.returncode or 'is_connected: true' not in result.stdout:
        raise RuntimeError('未收到已连接反馈，请核实控制器和连接日志。')


def run(action, state, invocation, *, observe=False, scan_test=False, run_command=subprocess.run,
        scanner=scan_arm_process_domains, active_scanner=active_arm_tools, prepare_display=None):
    args = command(action)
    def record(phase, **fields):
        if observe or scan_test:fields['observe']=True
        if scan_test:fields['scan_test']=True
        write_json(state, dict(invocation=invocation, action=action, phase=phase,
                              time=time.time(), physical_stop_verified=False, **fields))
    record('checking')
    try:
        env=child_env()
        if observe and scan_test:raise ValueError('独立扫描和 test 扫描不能同时使用')
        if observe or scan_test:
            if action!='test':raise ValueError('固定扫描只允许使用专用 test 入口')
            from charging_robot.arm.view_base import proof_path, read_proof
            path=proof_path(state)
            identity=read_proof(path,invocation)
            args.append('--scan-test' if scan_test else '--observe')
            env.update(CHARGE_VIEW_BASE=str(path),CHARGE_VIEW_INVOCATION=invocation)
        if action=='home':
            if not sys.stdin.isatty():raise ValueError('面板回位需要现场终端')
            env['CHARGE_VIEW_HOME']=str(state)
            args.append('--panel-home')
        if action in SETUP_ACTIONS:
            if not sys.stdin.isatty():
                raise ValueError('需要现场终端确认，未执行操作。')
            print('请确认底盘和机械臂已停稳、负载安全、工作区无人。底盘停车不控制机械臂。',flush=True)
            record('confirming',message=action+' · 请在终端按 Enter 确认。')
        if action=='bringup':
            if input('按 Enter 仅建立机械臂连接，不使能。输入其他内容取消：')!='':
                record('cancelled',message='已取消建立连接。')
                return 2
            env['CHARGE_ROBOT_HEADLESS']='1'
        if active_scanner(exclude_pid=os.getpid()):
            raise ValueError('另一个机械臂工具仍在运行；未启动')
        scanner()  # Reject reuse of arm nodes in the base ROS domain.
        if action=='test' and prepare_display is not None:
            display=prepare_display()
            record('checking',navigation_display=display)
            print('导航显示处理：'+str(display),flush=True)
        if observe or scan_test:read_proof(path,invocation,identity)
        if action=='bringup':
            record('running',message='正在建立连接，等待 RobotStatus 反馈…')
        elif action not in SETUP_ACTIONS:
            record('running')
        # disconnect, enable and disable use charge_robot's TTY confirmation.
        started = time.time()
        result = run_command(args, env=env, check=False)
        if action in ('home','disable') and result.returncode == 6:
            action_result = '已回位' if action=='home' else '已取消使能'
            record('uncertain',returncode=6,message=action_result+'，扫描解锁未确认，请核实，不要重复动作。')
            return 6
        if action in SETUP_ACTIONS:
            if result.returncode:
                message=('已取消或连接未就绪。' if result.returncode==2 else
                         '未确认成功，请现场核实状态。')
                if action=='disconnect' and result.returncode!=2:
                    message='断开未确认，请核对未使能、静止反馈与任务状态。'
                record('uncertain',returncode=result.returncode,message=f'{action} · {message} (rc={result.returncode})')
                return result.returncode
            if action=='bringup':
                wait_for_bringup(env)
                scanner()
            message={'bringup':'连接已确认，未发送使能命令。','enable':'操作反馈：机械臂已使能。',
                     'disable':'操作反馈：机械臂已取消使能。','disconnect':'机械臂驱动已断开，底盘连接不变。'}[action]
            if action=='disable':
                cycle=Path.home()/'charging_socket_vision/results/realtime_runs/workflow_cycle.json'
                if cycle.is_file() and json.loads(cycle.read_text()).get('scan_unlocked',{}).get('time',0)>=started:
                    message='已取消使能，固定扫描已解锁。机械臂连接保留。'
            record('returned',returncode=0,message=message)
            return 0
        if result.returncode==0 and (action=='home' or scan_test):
            message=('已确认回位。请核实收拢后再释放底盘。' if action=='home' else
                     '插入关节到位。未核实接触或锁止。请现场确认，退枪前保持底盘占用。')
            record('returned',returncode=0,message=message)
        else:record('returned' if result.returncode == 0 else 'uncertain', returncode=result.returncode)
        return result.returncode
    except (KeyboardInterrupt, EOFError, OSError, ValueError, RuntimeError) as error:
        reason=str(error) or '人工中断，实体状态未确认。'
        record('uncertain', reason=reason,message=reason)
        print(reason,file=sys.stderr,flush=True)
        return 2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('action', choices=ACTIONS)
    parser.add_argument('--state', type=Path, required=True)
    parser.add_argument('--invocation', required=True)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--observe', action='store_true')
    mode.add_argument('--scan-test', action='store_true')
    args = parser.parse_args(argv)
    if (args.observe or args.scan_test) and args.action!='test':
        parser.error('--observe 和 --scan-test 仅适用于 test')
    # Held for the entire terminal lifetime. No command starts on import/help.
    with open('/tmp/charging-arm-tool-'+str(os.getuid())+'.lock', 'a') as lease:
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            write_json(args.state, dict(invocation=args.invocation, action=args.action,
                                       phase='uncertain', message='已有机械臂工具运行，未启动。'))
            return 2
        if args.action in SETUP_ACTIONS:
            print('charge_robot '+args.action,flush=True)
            return run(args.action,args.state,args.invocation)
        if args.observe or args.scan_test:
            print('原位锁定就不扫描。选步仍留 200 毫米，观察位最近点底线为 150 毫米。'
                  '\n移动中全图最近点须 ≥ 150 毫米加剩余前移量。'
                  '\n未锁定且黑色充电口轮廓唯一稳定时，按偏差选左前、正前或右前。'
                  '\n最多一段，镜头横移最多 40 毫米，沿镜头前移 50～130 毫米，优先靠近。'
                  '\n按 Home 估算抬高约 9～30 毫米，最长斜线约 145 毫米。只调整观察位。'
                  '\n新增路线按需增加第 2、3 关节行程，最多 31°、36°，其余仍为 18°。'
                  '\n移动中相机只做深度保护，停稳后重做 ICP。',flush=True)
            print('本轮面板确认含最多一次观察移动、ICP 预对准、V3 枪头预备。最后插入请在面板确认。' if args.scan_test else
                  '核对路线后按终端提示输入 S 加前移毫米数，直接回车取消。独立扫描不接 test，不插入、不自动回位。',flush=True)
        elif args.action=='home':
            print('面板已确认 Home。按记录核对并按需退枪，正常回位无需再按 Enter。',flush=True)
        else:
            print('charge_robot '+args.action+' · 原版逐段确认，不启动扫描或返程。',flush=True)
        from charging_robot.navigation.navigation_display import close_navigation_rviz
        result = run(args.action, args.state, args.invocation,observe=args.observe,scan_test=args.scan_test,
                     prepare_display=close_navigation_rviz)
        print('\n工具已返回；不代表机械臂已停止或收拢。底盘占用保持，请现场确认。', flush=True)
        if result==0 and (args.action=='home' or args.scan_test):return 0
        try:
            input('按 Enter 关闭此终端：')
        except (KeyboardInterrupt, EOFError):
            pass
        return result


if __name__ == '__main__':
    sys.exit(main())
