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


def require_test_lock(root, *, planning=True):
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
    require_base(report['base_identity'],planning=planning)
    return report


def lock_source(report):
    return dict(invocation=report['invocation'], phase=report['lock_phase'], pid=report['camera_pid'])


class UnstableHome(RuntimeError):
    """The planner can give the unused observation back to the same panel test."""


class CoverageShortfall(RuntimeError):
    """The recorded minimum passed the active floor, but coverage did not."""
    def __init__(self, message, row, floor):
        super().__init__(message)
        self.row = row
        self.floor = floor


def depth_summary(row):
    return {k:row[k] for k in ('number','at','phase','depth_fractions','worst_tile_rc',
                                'nearest_mm','min_return_mm') if k in row}


def check_home_jitter(report, frames, anchor):
    """Two distinct losses at Home can reopen view selection, never a dispatch."""
    if (report.get('lock_phase') != 0 or report.get('legs') or report.get('home_recheck')
            or not report.get('lock_samples') or not frames):
        return
    latest = frames[-1]['at']
    rows = [f for f in frames if f['at'] > max(report['lock_at'], latest-2.)
            and f['processed']]
    if (len(rows) < 6 or rows[-1]['at']-rows[0]['at'] < .7
            or not 0 <= time.monotonic()-rows[-1]['at'] <= .4
            or any(r['phase'] != 0 or not r['clear'] or not r['coverage']
                   or r.get('dark_regions',0)>1
                   or r.get('reason') in ('ambiguous_visual_regions','ambiguous_depth_regions') for r in rows)
            or any(not 0 < b['at']-a['at'] <= .35 for a,b in zip(rows,rows[1:]))):
        return
    good = [ScanGate.measured(r) for r in rows]
    if sum(a and not b for a,b in zip(good,good[1:])) < 2:
        return
    # Give a recovering run priority. A single dropout or a missing camera
    # cannot be interpreted as a need to move toward an unseen target.
    tail = good[::-1].index(False)
    if tail and rows[-1]['at']-rows[-tail]['at'] >= .35:
        return
    hits = [r for r,ok in zip(rows,good) if ok]
    if rows[-1]['at']-hits[-1]['at'] > .35:
        return
    from stable_pose_selection import matches_camera_lock
    if not all(matches_camera_lock(anchor, r['full']) for r in hits):
        return
    raise UnstableHome('原位 ICP 反复丢锁，尚未发出预对准，转回本轮观察判断')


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
        self.recapture_since = None
        self.coverage_gaps = 0
        self.last_gap = None
        self.depth_conflict_at = None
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
                    except CoverageShortfall:
                        # Only a stationary observer may wait for replacement data.
                        # Never count a rejected row, even before its ICP result arrives.
                        self.coverage_gaps += 1
                        self.last_gap = depth_summary(row)
                        if (self.progress is not None or self.recapture_since is None
                                or row['at'] <= self.recapture_since):
                            raise
                        self.results.clear()
                    except RuntimeError:
                        # Keep only the exact veto. Stop handling must precede diagnostic I/O.
                        if phase == 1 and measured is not None and measured < floor:
                            self.depth_veto = (row, measured, floor, self.progress is not None)
                        raise
                self.frames.append(row)
                self.count += 1
            if (row['processed'] and (not self.last_gap or row['at'] > self.last_gap['at'])
                    and (not self.results or row['at'] > self.results[-1]['at'])):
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
            ratios = row.get('depth_fractions',())
            limits = (.85,.75,.40)
            for name,ratio,limit in zip(('全图','中心','最低分区'),ratios,limits):
                if ratio < limit:
                    reasons.append(f'{name}深度覆盖 {ratio:.1%} 低于 {limit:.0%}')
            if row.get('worst_tile_rc') and len(ratios)==3 and ratios[2]<limits[2]:
                i,j = row['worst_tile_rc']
                reasons.append(f'中心九宫格第{i}行第{j}列')
            measured = row.get('min_return_mm',mm)
            if measured is not None and math.isfinite(measured) and measured < floor:
                pixel = f'，像素 {row["near_px"]}' if row.get('near_px') else ''
                reasons.append(f'近物测距 {measured:.1f} mm，要求至少 {floor:.1f} mm{pixel}')
            detail = '，'.join(reasons) or '深度或覆盖证据无效'
            message = f'深度保护（帧 {row.get("number")}）{detail}'
            if (reasons and len(ratios)==3 and all(0 <= v <= 1 for v in ratios)
                    and measured is not None and math.isfinite(measured) and measured >= floor
                    and row['clear'] is (ratios[0] >= limits[0])
                    and row['coverage'] is (ratios[1] >= limits[1] and ratios[2] >= limits[2])
                    and ((row['clear'] and mm == measured) or (not row['clear'] and mm is None))):
                raise CoverageShortfall(message,row,floor)
            raise RuntimeError(message)

    def locked(self, since, *, by_frames=False):
        # Only completed ICP observations acquired at this stop are eligible.
        if (self.phase % 2 or not self.results or
                not 0 <= time.monotonic()-self.results[-1]['at'] <= .4):
            return None
        if by_frames and self.phase == 2:
            from stable_pose_selection import OBSERVATION, observation_group, select
            group, gaps = observation_group(self.results, since)
            if not group or group[0]['at'] <= since:
                return None
            try:
                _, stats = select([dict(stamp=r['at'], matrix=r['full']) for r in group], OBSERVATION)
            except ValueError:
                return None
            stats['depth_gaps'] = gaps
            return dict(group=group, stats=stats, lock_by_frames=True)
        current = []
        for r in reversed(self.results):
            if (r['phase'] != self.phase or r['at'] <= since or not self.measured(r)
                    or not r['clear'] or not r['coverage']):
                break
            current.append(r)
        if len(current) < 6:
            return None
        result = summarize(current[::-1])
        if result:
            result['group'] = current[:result['stats']['total_samples']][::-1]
        return result

    class HintPending(RuntimeError):
        pass

    def test_hint(self, since, **plan):
        """Prefer the original outline. Only a lack of evidence can use contact hints."""
        try:
            return self.home_hint(since, panel=True, **plan)
        except self.HintPending:
            if not any(r.get('contacts') for r in self.results):
                raise
        return self.home_hint(since, panel=True, contacts=True, **plan)

    def home_hint(self, since, *, planned_hint=None, planned_at=None, contacts=False, panel=False):
        """Pick one preset, or confirm it using only measurements taken after planning."""
        if self.phase != 0:
            raise RuntimeError('已离开原位观察阶段')
        recheck = planned_hint is not None
        if recheck:
            if (planned_at is None or not since < planned_hint['at'] <= planned_at
                    or planned_hint['samples'] < 6):
                raise RuntimeError('缺少本轮规划前的原位口沿证据')
            if not self.results or self.results[-1]['at'] <= planned_at:
                raise self.HintPending('等待规划后的新口沿测量')
        required, duration = (3, .15) if recheck and not contacts else (6, .7)
        samples = []
        start = 0
        gap = 0.
        recovered = 0
        confirmed = False
        newer = None
        for index,row in enumerate(reversed(self.results)):
            if row['phase'] != 0 or row['at'] <= since:
                break
            if (contacts and not row.get('mouth') and row.get('contacts')
                    and row['clear'] and row['coverage'] and row['dark_regions'] <= 1):
                # Keep coarse observations separate from both the rim and full ICP.
                row = dict(row, mouth=row['contacts']['center'], dark_regions=1)
            if recheck and row['at'] <= planned_at:
                # A continuously visible mouth can keep the original full
                # window across plan completion. Any gap needs fresh evidence.
                if (confirmed or index != len(samples) or gap or not row.get('mouth')
                        or row.get('dark_regions') != 1 or row['at'] <= planned_hint['at']
                        or row.get('reason') in ('ambiguous_visual_regions','ambiguous_depth_regions')
                        or newer-row['at'] > .35):
                    break
                required, duration = 6, .7
            # Still inspect older rows for real conflicts, but an earlier
            # processing gap cannot invalidate a complete fresh recheck group.
            if newer is not None and (newer <= row['at'] or
                    (newer-row['at'] > .35 and not (panel and recheck and confirmed))):
                raise self.HintPending('原位图像结果断帧超过 350 毫秒')
            newer = row['at']
            if (panel and recheck and row.get('reason') == 'ambiguous_depth_regions'
                    and row.get('dark_regions') == 1 and row.get('clear') and row.get('coverage')
                    and not row.get('mouth') and not row.get('contacts') and not row.get('pending')):
                # An isolated depth split retires all earlier hints. Re-reading
                # the same packet is not a second conflict or a new observation.
                if self.depth_conflict_at not in (None, row['at']):
                    raise RuntimeError('规划后深度候选反复不唯一，取消本轮观察')
                self.depth_conflict_at = row['at']
                continue
            if row.get('dark_regions', 0)>1 or row.get('reason') in ('ambiguous_visual_regions','ambiguous_depth_regions'):
                if recheck:
                    raise RuntimeError('规划后出现多个候选区域，取消本轮观察')
                raise self.HintPending('画面有多个黑色区域，等待唯一充电口')
            if recheck and row.get('mouth'):
                x, y = row['mouth']
                if not (abs(x-planned_hint['u']) <= 16 and abs(y-planned_hint['v']) <= 16):
                    raise RuntimeError('规划期间充电口图像位置变化，取消本轮观察')
            # A batch can include a target change before the newest good group.
            # Check every post-plan frame for conflicts, but count only this group.
            if confirmed or (self.depth_conflict_at is not None and row['at'] <= self.depth_conflict_at):
                continue
            if not row.get('mouth'):
                # A missing geometric fit is not an observation. The intervening
                # images must still show exactly one dark region.
                if (row.get('dark_regions') != 1 or
                        row.get('reason') not in ('missing_plate_plane','missing_signed_d_profile')):
                    raise self.HintPending('口沿识别间断，等待唯一充电口')
                continue
            if row.get('dark_regions', 1) != 1:
                raise self.HintPending('口沿与黑色区域不一致')
            if samples and samples[-1]['at']-row['at'] > .35:
                dt = samples[-1]['at']-row['at']
                if gap or dt > .5 or (recheck and len(samples) == 1):
                    raise self.HintPending(f'口沿识别间断 {dt*1000:.0f} 毫秒，等待重新确认')
                recovered = len(samples)
                gap = dt
                # A lone reappearance can only reconfirm a complete initial group.
                if recovered == 1:
                    start = 1
            samples.append(row)
            if len(samples)-start >= required and samples[start]['at']-row['at'] >= duration:
                if not recheck or row['at'] <= planned_at:
                    break
                confirmed = True
        if self.depth_conflict_at is not None and not confirmed:
            raise self.HintPending('深度候选短暂不唯一，原地等待新的唯一口沿或触点')
        if samples and not 0 <= time.monotonic()-samples[0]['at'] <= .35:
            raise self.HintPending('最近口沿测量已过期，等待新画面确认')
        span = samples[start]['at']-samples[-1]['at'] if samples else 0.
        if len(samples)-start < required or span < duration:
            raise self.HintPending(f'唯一口沿证据不足（{len(samples)-start} 帧、{span:.2f} 秒，需要 {required} 帧、{duration} 秒）')
        if samples[0]['at'] != self.results[-1]['at']:
            raise self.HintPending('等待当前画面重新确认口沿')
        u,v = zip(*(s['mouth'] for s in samples))
        if (not all(map(math.isfinite, u+v)) or max(u)-min(u)>16 or max(v)-min(v)>16):
            raise RuntimeError('充电口图像位置变化，无法确定扫描方向')
        # Around the optical axis leave room for the fixed 40 mm side step.
        cx = samples[0]['optics'][2]
        def side(px):
            return 'right' if px>cx+55 else 'left' if px<cx-55 else 'forward'
        offset = median(u) - cx
        # The rim and the visible contacts have different image centres.
        # Once planned, check their displacement, not a second preset vote.
        # A depth split still requires the original strict re-identification.
        keep_route = panel and recheck and self.depth_conflict_at is None
        if keep_route:
            direction = planned_hint['direction']
            if side(planned_hint['u']) != direction:
                raise RuntimeError('原规划方向与首次测量不符，取消本轮观察')
        else:
            direction = side(median(u))
        detail = {}
        if contacts:
            depths = [s['contacts']['depth_mm'] for s in samples if s.get('contacts')]
            if not depths or gap or (not keep_route and any(side(px)!=direction for px in u)):
                raise self.HintPending('等待触点与口沿连续确认同一方向')
            if planned_hint and 'contact_depth_mm' in planned_hint:
                depths.append(planned_hint['contact_depth_mm'])
            if max(depths)-min(depths)>16:
                raise RuntimeError('触点附近距离变化，取消本轮观察')
            detail = dict(contact_frames=sum('contacts' in r for r in samples),
                          contact_depth_mm=median(depths))
        if keep_route:
            detail['route_held'] = True
        elif recovered and (side(median(u[recovered:])) != direction or any(side(px)!=direction for px in u[:recovered])):
            raise RuntimeError('口沿恢复后方向变化，取消本轮观察')
        if recheck and not keep_route and (direction != planned_hint['direction'] or side(u[0]) != direction):
            raise self.HintPending('等待新口沿再次确认原规划方向')
        if self.depth_conflict_at is not None:
            if any(side(x)!=direction for x in u):
                raise self.HintPending('复核方向尚不一致，保持原位')
            detail['depth_conflict_at'] = self.depth_conflict_at
        return dict(direction=direction, u=median(u), v=median(v), offset_px=offset,
                    samples=len(samples), at=samples[0]['at'], reconfirm_gap_ms=round(gap*1000), **detail)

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
