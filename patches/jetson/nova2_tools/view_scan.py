"""Stationary ICP results and continuous depth protection for the fixed route."""
from collections import deque
import json
import math
import os
from pathlib import Path
import re
from statistics import median
import sys
import time

from observe import summarize


def require_test_lock(root):
    """Only an explicit panel test can continue the same, still parked scan."""
    token = os.environ.get('CHARGE_VIEW_INVOCATION','')
    if os.environ.get('CHARGE_SCAN_TEST')!='1' or not re.fullmatch('[a-f0-9]{32}',token):
        raise RuntimeError('本次计划来自固定扫描，需要原面板 test 会话')
    report=json.loads((root/('view-trial-'+token+'.json')).read_text())
    cycle=json.loads((root/'workflow_cycle.json').read_text())
    if (report['invocation']!=token or report.get('ready_for_test') is not True or
            report.get('error') or report['outcome']!='locked' or
            report['lock_phase'] not in (0,2) or report['cycle_id']!=cycle['cycle_id']):
        raise RuntimeError('扫描未锁定或充电周期已改变，拒绝继续')
    if '/home/nvidia/charging_navigation' not in sys.path:
        sys.path.append('/home/nvidia/charging_navigation')
    from view_base import require_base
    require_base(report['base_identity'],planning=True)
    return report


def lock_source(report):
    return dict(invocation=report['invocation'], phase=report['lock_phase'], pid=report['camera_pid'])


class ScanGate:
    # Changing the in-flight floor must not authorize a longer observation.
    PLANNED_END_MM = 200.
    END_MM = 150.
    RESERVE_MM = 5.

    def __init__(self, path, invocation):
        self.path = Path(path)
        self.invocation = invocation
        self.pid = self.last = self.progress = None
        self.frames = deque(maxlen=40)
        self.results = deque(maxlen=40)
        self.count = self.hits = self.processed = 0
        self.first_hit = None
        self.floor = None
        self.depth_veto = None
        self.dz = 0
        self.nearest = {}
        self.phase = 0
        self._stamp = None

    def request_phase(self, phase):
        from stable_pose_selection import atomic_json
        if (self.last is None or self.last['phase'] != self.phase or
                phase != self.phase+1 or phase > 2 or self.progress is not None):
            raise RuntimeError('扫描阶段顺序或停稳状态异常')
        atomic_json(self.path.with_name('view_mode.json'),
                    dict(invocation=self.invocation, pid=self.pid, phase=phase))
        self.phase = phase

    @staticmethod
    def _fresh(row):
        now = time.monotonic()
        if not 0 <= now-row['at'] <= .4:
            raise RuntimeError('相机深度超过 400 毫秒未刷新')
        if not 0 <= now-row['pair_at'] <= .4:
            raise RuntimeError('相机彩色和深度超过 400 毫秒未同时更新')

    def read(self):
        # The publisher atomically replaces the file. Recheck acquisition age on
        # every poll, including when no new file arrived during an IK/FK call.
        st = self.path.stat()
        key = (st.st_ino, st.st_mtime_ns, st.st_size)
        if key == self._stamp:
            self._fresh(self.last)
            return
        packet = json.loads(self.path.read_text())
        if packet['invocation'] != self.invocation or (self.pid is not None and self.pid != packet['pid']):
            raise RuntimeError('相机进程或观察任务已变更')
        self.pid = packet['pid']
        rows = packet['frames']
        previous = self.last
        self._fresh(rows[-1])
        if previous and not 0 <= rows[-1]['at']-previous['at'] <= .4:
            raise RuntimeError('相机时间倒退或画面中断')
        # A result can be committed after the matching depth frame. Match its
        # original acquisition time, never count that depth twice or miss a veto.
        for row in (rows if previous is not None else rows[-1:]):
            if previous is not None and row['at'] < previous['at']:
                continue
            phase = row['phase']
            paired = row['at'] == row['pair_at']
            if (row.get('scan') is not True or type(phase) is not int
                    or phase > self.phase or phase < self.phase-1
                    or (previous and phase < previous['phase'])
                    or ((phase % 2 or not paired) and row['processed'])
                    or (not row['processed'] and (row['pending'] or row['full'] is not None))):
                raise RuntimeError('扫描相机模式与阶段不符')
            if previous is not None and row['at'] == previous['at']:
                if (row['number'] != previous['number'] or phase != previous['phase']
                        or row['pair_at'] != previous['pair_at']):
                    raise RuntimeError('同帧扫描证据编号或阶段改变')
            else:
                if previous:
                    color, depth = row['number']
                    c0, d0 = previous['number']
                    if (depth <= d0 or color < c0 or not 0 < row['at']-previous['pair_at'] <= .4
                            or (paired and color == c0)
                            or (not paired and (row['pair_at'] != previous['pair_at'] or phase != previous['phase']))):
                        raise RuntimeError('固定扫描帧时间或序号异常')
                measured = row.get('min_return_mm',row['nearest_mm'])
                if measured is not None and (phase not in self.nearest or measured < self.nearest[phase]['mm']):
                    self.nearest[phase] = dict(mm=measured, pixel=row.get('near_px'), frame=row['number'])
                if self.floor is not None:
                    floor = self.floor
                    if self.progress is not None:
                        # Only measured joint progress can reduce the unused forward distance.
                        remaining = self.dz*(1-self.progress.fraction(row['at']))
                        floor = self.END_MM + max(0., remaining)
                    try:
                        self.require_depth(row,floor)
                    except RuntimeError:
                        # Keep only the exact veto. Stop handling must precede diagnostic I/O.
                        if phase == 1 and measured is not None and measured < floor:
                            self.depth_veto = (row, measured, floor, self.progress is not None)
                        raise
                self.frames.append(row)
                self.count += 1
            if row['processed'] and (not self.results or row['at'] > self.results[-1]['at']):
                self.results.append(row)
                self.processed += 1
                if self.measured(row):
                    self.hits += 1
                    if self.first_hit is None:
                        self.first_hit = row['at']
            previous = row
        self.last = rows[-1]
        self._stamp = key

    @staticmethod
    def measured(row):
        return row['full'] is not None and not row['pending']

    @staticmethod
    def require_depth(row, floor):
        mm = row['nearest_mm']
        if (row['clear'] is not True or row.get('coverage') is not True or
                mm is None or not math.isfinite(mm) or mm < floor):
            reasons = []
            for name,ratio,limit in zip(('全图','中心','最低分区'),row.get('depth_fractions',()),(.85,.75,.40)):
                if ratio < limit:
                    reasons.append(f'{name}深度覆盖 {ratio:.1%} 低于 {limit:.0%}')
            measured = row.get('min_return_mm',mm)
            if measured is not None and math.isfinite(measured) and measured < floor:
                pixel = f'，像素 {row["near_px"]}' if row.get('near_px') else ''
                reasons.append(f'近物测距 {measured:.1f} mm，要求至少 {floor:.1f} mm{pixel}')
            detail = '，'.join(reasons) or '深度或覆盖证据无效'
            raise RuntimeError(f'深度保护（帧 {row.get("number")}）{detail}')

    def locked(self, since):
        # Only completed, current-station ICP frames count toward the 0.7 s window.
        if (self.phase % 2 or not self.results or
                not 0 <= time.monotonic()-self.results[-1]['at'] <= .4):
            return None
        current = []
        for r in reversed(self.results):
            if (r['phase'] != self.phase or r['at'] <= since or not self.measured(r)
                    or not r['clear'] or not r['coverage']):
                break
            current.append(r)
        if len(current) < 6:
            return None
        return summarize(current[::-1])

    class HintPending(RuntimeError):
        pass

    def home_hint(self, since):
        """Pick one preset from recent image evidence. No pixels enter the trajectory."""
        if self.phase != 0:
            raise RuntimeError('已离开原位观察阶段')
        samples = []
        start = 0
        gap = 0.
        newer = None
        misses = []
        for row in reversed(self.results):
            if row['phase'] != 0 or row['at'] <= since:
                break
            if newer is not None and newer-row['at'] > .35:
                raise self.HintPending('原位图像结果断帧超过 350 毫秒')
            newer = row['at']
            if row.get('dark_regions', 0)>1 or row.get('reason')=='ambiguous_visual_regions':
                raise self.HintPending('画面有多个黑色区域，等待唯一充电口')
            if not row.get('mouth'):
                misses.append(row)
                continue
            if samples and samples[-1]['at']-row['at'] > .35:
                # Only a new observation can reconfirm an already complete
                # group. Missing-plane frames never count as observations.
                dt = samples[-1]['at']-row['at']
                if (start or dt>.5 or not misses or
                        any(m.get('dark_regions')!=1 or m.get('reason')!='missing_plate_plane' for m in misses)):
                    raise self.HintPending(f'口沿识别间断 {dt*1000:.0f} 毫秒，等待重新确认')
                start = len(samples)
                gap = dt
            misses.clear()
            samples.append(row)
            if len(samples)-start >= 6 and samples[start]['at']-row['at'] >= .7:
                break
        if samples and not 0 <= time.monotonic()-samples[0]['at'] <= .35:
            raise self.HintPending('最近口沿测量已过期，等待新画面确认')
        span = samples[start]['at']-samples[-1]['at'] if samples else 0.
        if len(samples)-start<6 or span<.7:
            raise self.HintPending(f'唯一口沿证据不足（{len(samples)-start} 帧、{span:.2f} 秒，需要 6 帧、0.7 秒）')
        u,v = zip(*(s['mouth'] for s in samples))
        if (not all(map(math.isfinite, u+v)) or max(u)-min(u)>16 or max(v)-min(v)>16):
            raise RuntimeError('充电口图像位置变化，无法确定扫描方向')
        # Around the optical axis leave room for the fixed 40 mm side step.
        cx = samples[0]['optics'][2]
        def side(px):
            return 'right' if px>cx+55 else 'left' if px<cx-55 else 'forward'
        offset = median(u) - cx
        direction = side(median(u))
        if start and (side(median(u[start:])) != direction or any(side(px)!=direction for px in u[:start])):
            raise RuntimeError('口沿恢复后方向变化，取消本轮观察')
        return dict(direction=direction, u=median(u), v=median(v), offset_px=offset,
                    samples=len(samples), at=samples[0]['at'], reconfirm_gap_ms=round(gap*1000))

    def require_window(self, since, floor):
        window = [f for f in self.frames if f['phase']==self.phase and f['at'] > since]
        if (len(window)<6 or window[-1]['at']-window[0]['at']<.7 or
                any(b['at']-a['at']>.35 for a,b in zip(window,window[1:]))):
            raise RuntimeError('未取得连续 0.7 秒新鲜深度，保持原位')
        for row in window:
            self.require_depth(row,floor)
        return min(row['nearest_mm'] for row in window)

    def select_stop(self, choices, nearest, hint):
        """Pick one preset. A projection may shorten the move, never certify clearance."""
        fx,fy,cx,cy = self.last['optics']
        for offset in choices:
            x,y,z = offset
            if nearest < self.PLANNED_END_MM + self.RESERVE_MM + z:
                continue
            # At the nearest measured plane, keep the projected rim in view.
            u = cx + ((hint['u']-cx)*nearest - fx*x)/(nearest-z)
            v = cy + ((hint['v']-cy)*nearest - fy*y)/(nearest-z)
            if min(u,639-u) >= fx*41/(nearest-z) and min(v,479-v) >= fy*41/(nearest-z):
                return offset
        raise RuntimeError('没有兼顾近物距离和充电口取景的预设位置，保持原位')
