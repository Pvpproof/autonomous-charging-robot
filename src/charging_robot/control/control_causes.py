"""Describe actual control state; GUI delay is not operator takeover."""
import copy
import math
from charging_robot.control.stop_recovery import finite, motion_reset_reasons
FLAGS=('software_stop','motion_recovery_required','manual','manual_stop_pending','docking_hold','cancel_requested')

def control_evidence(s):
    result={k:bool(s.get(k)) for k in FLAGS}
    result.update(stop_cause=copy.deepcopy(s.get('stop_cause')),gui_age_s=s.get('gui_age_s'),
                  control_mode=s.get('control_mode'),arbiter_fault=s.get('arbiter',{}).get('fault'))
    return result

def recording_block_reason(s):
    if s.get('software_stop'):
        cause=s.get('stop_cause') or {}
        return '软件停车：'+str(cause.get('detail') or '来源未记录')
    if s.get('cancel_requested'):return '当前去程已请求停止或取消'
    if s.get('motion_recovery_required'):return '底盘运动尚未放行'
    if s.get('manual'):return '键盘控制已开启，去程控制权已改变'
    if s.get('manual_stop_pending'):return '键盘停车请求尚未完成'
    if s.get('docking_hold'):return '机械臂工具占用底盘'
    return None

FAULT_LABELS={
    'panel authority heartbeat expired':'后台底盘控制指令中断',
    'navigation command expired':'Nav2速度指令中断',
    'odometry feedback expired':'底盘里程反馈中断',
    'unexpected chassis command graph':'底盘控制源或连接图异常',
    'driver watchdog locked or stale: command_timeout':'底盘指令超时',
    'driver watchdog locked or stale: feedback_timeout':'驱动未及时收到底盘反馈',
    'arbiter instance changed or missing':'底盘控制程序重启或失联',
    'waiting for explicit driver watchdog reset ACK':'正在等待驱动确认',
    'navigation reacquired control during return':'返程期间出现导航控制冲突',
}

def fault_detail(reason):return FAULT_LABELS.get(reason,'底盘控制异常：'+str(reason))


def recovery_hint(s,issue):
    """Describe an operator request using the same standstill check as release_stop."""
    if s.get('stop_reset_pending'):
        return '正在确认','正在等待底盘回应，请勿重复点击。',''
    a=s.get('arbiter',{})
    watchdog=a.get('driver_watchdog_state') or {}
    rejection=a.get('raw_odom_rejection') or s.get('raw_odom_rejection') or {}
    fault=a.get('raw_odom_error') or rejection.get('reason') or a.get('fault')
    startup=watchdog.get('latched') and watchdog.get('reason')=='startup_reset_required'
    graph_fault=fault=='unexpected chassis command graph'
    startup_fault=startup and fault=='driver watchdog locked or stale: startup_reset_required'
    if fault=='原始里程源时间过期或倒退':
        sample=rejection.get('input') or {}
        cause='里程数据超时或时间倒退'
        if 'ros_now' in sample and 'source_stamp' in sample:
            lag=sample['ros_now']-sample['source_stamp']
            cause='里程数据延迟 {:.0f} 毫秒'.format(lag*1000) if lag>0 else '里程数据时间异常'
    elif fault=='invalid/repeated odometry':cause='里程数据无效或重复'
    elif fault=='reset requires fresh continuous standstill':cause='上次确认时未检测到连续停稳'
    elif fault and not graph_fault and not startup_fault:
        cause=FAULT_LABELS.get(fault,fault if fault.startswith('原始里程') else '底盘控制异常，请查看详情')
    elif watchdog.get('reason')=='command_timeout':cause='底盘指令超时'
    elif startup and a.get('graph_ready'):cause='底盘首次连接'
    elif graph_fault and a.get('graph_ready'):cause='底盘控制连接已恢复，保护仍生效'
    else:cause=issue or '底盘运动已锁定'

    still=s.get('reset_still_s')
    reasons=motion_reset_reasons(dict(s,stationary_s=still))
    if reasons:
        waits={
            '底盘任务尚未结束':'请先停止底盘任务',
            '里程计未就绪，停稳未确认':'等待里程计数据',
            '底盘仍运动或速度无效':'请先确认底盘停稳',
            '独立仲裁反馈未就绪':'等待底盘控制反馈',
            '底盘控制链未就绪':'等待底盘连接就绪',
        }
        wait=next((waits[r] for r in reasons if r in waits),'等待停稳反馈')
        if reasons==['尚未连续观察停稳两秒'] and finite(still):
            wait='还需停稳 {:.1f} 秒'.format(math.ceil((2.-still)*10)/10)
        note=wait if cause==wait or (graph_fault and not a.get('graph_ready')) else cause+' · '+wait
        return '仅恢复面板',note,note+'。\n请确认底盘已停稳。只恢复面板操作，底盘仍锁定，旧任务不会自动恢复。是否继续？'

    normal=startup and (not fault or graph_fault or startup_fault)
    label='确认底盘就绪' if normal else '确认解除保护'
    note=cause+(' · 已连续停稳 2 秒，请现场确认' if normal else ' · 排除异常后再确认')
    return label,note,note+'。\n请确认底盘停稳、周围安全。是否解除底盘运动锁定？\n解除后不会自动移动或继续旧任务。'
