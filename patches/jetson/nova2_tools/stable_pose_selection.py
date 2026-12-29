"""Stationary pose selection. No ROS, camera, or motion commands."""
import json
import math
import os
import time
import uuid
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

POLICIES = {
    'camera': dict(min_samples=6, min_span_s=1.0, window_s=3.0, timeout_s=12.0,
                   translation_m=0.003, rotation_deg=3.0, min_fraction=0.85),
    'gun': dict(min_samples=15, min_span_s=1.0, window_s=2.5, timeout_s=25.0,
                translation_m=0.0015, rotation_deg=1.5, min_fraction=0.85),
}

# At the settled observation pose, use seven distinct, mutually consistent
# measurements. Time only bounds age and gaps. The Home and V3 policies stay put.
OBSERVATION = dict(POLICIES['camera'], min_samples=7, min_fraction=1., min_span_s=0.)
# The locked group is the stability evidence. The planner only needs a recent
# pair to confirm it, including a new measurement after the planner started.
LIVE_CHECK = dict(OBSERVATION, min_samples=2, window_s=1.)


def same_rim(older, gaps, newer):
    """All intermediate contours must stay on the same opening."""
    rows = [older, *gaps, newer]
    if any(not r.get('rim_box') for r in rows):
        return False
    edges = [(x, y, x+w, y+h) for x,y,w,h in (r['rim_box'] for r in rows)]
    w, h = older['rim_box'][2:]
    return all(max(v)-min(v) <= .02*size for v,size in zip(zip(*edges), (w,h,w,h)))


def observation_group(frames, since, policy=OBSERVATION, *, through=None):
    """Use actual measurements at one stop. Depth dropouts are not a camera outage."""
    picked, between, pending = [], [], []
    gaps = 0
    previous = None
    for row in reversed(frames):
        if (row['phase'] != 2 or row['at'] < since or not row['scan']
                or not row['clear'] or not row['coverage']):
            break
        if row['pending'] and (row.get('pending_check') is None or row['full'] is not None):
            break
        if not row['processed']:
            if row['full'] is not None or row['pending']:
                break
            continue
        if row['at'] != row['pair_at']:
            break
        if previous and not (0 < previous['at']-row['at'] <= .4
                and 0 < previous['acquisition_time']-row['acquisition_time'] <= .4
                and all(a < b for a,b in zip(row['number'], previous['number']))):
            break
        previous = row
        if row['full'] is None:
            if not picked or not (row.get('rim_gap') is True or row['pending']
                                  or row.get('depth_gap') is True):
                break
            between.append(row)
            continue
        if picked and any(picked[0][k]-row[k] > policy['window_s'] or
                          picked[-1][k]-row[k] > LIVE_CHECK['window_s'] for k in ('at','acquisition_time')):
            break
        if any(r.get('rim_gap') or r['pending'] for r in between):
            if not same_rim(row, between, picked[-1]):
                break
            pending.extend(r['pending_check'] for r in between if r['pending'])
        gaps += len(between)
        between.clear()
        picked.append(row)
        # During a stationary recheck include every intervening result, even
        # if the camera published more than seven while GetPose was pending.
        if len(picked) >= OBSERVATION['min_samples'] and (through is None or row['at'] <= through):
            break
    if len(picked) < policy['min_samples']:
        return [], 0
    # select() checks every measured pair. An unconfirmed recovery fit
    # may only veto a bridge, never increase the measured sample count.
    for candidate in pending:
        try:
            check = matrix(candidate)
        except (ValueError, TypeError):
            return [], 0
        if not all(matches_camera_lock(check, r['full']) for r in picked):
            return [], 0
    return picked[::-1], gaps


def atomic_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False))
    tmp.replace(path)


def matrix(value):
    m = np.asarray(value, dtype=float)
    if (m.shape != (4, 4) or not np.isfinite(m).all()
            or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(m[:3,:3].T @ m[:3,:3], np.eye(3), atol=1e-3)
            or abs(np.linalg.det(m[:3,:3]) - 1) > 1e-3):
        raise ValueError('Invalid rigid transform')
    return m


def select(samples, policy, *, recover_rotation=False, reference=None, fresh_after=None):
    """Select a measured medoid; never average separated rotations."""
    if len(samples) < policy['min_samples']:
        raise ValueError('not_enough_distinct_measurements')
    stamps = np.array([s['stamp'] for s in samples], float)
    if not np.isfinite(stamps).all() or len(set(stamps)) != len(stamps) or np.any(np.diff(stamps) <= 0):
        raise ValueError('measurement_timestamps_not_unique_increasing')
    if stamps[-1] - stamps[0] < policy['min_span_s']:
        raise ValueError('measurement_span_too_short')
    transforms = np.array([matrix(s['matrix']) for s in samples])
    xyz = transforms[:,:3,3]
    dt = np.linalg.norm(xyz[:,None,:] - xyz[None,:,:], axis=-1)
    rotations = transforms[:,:3,:3]
    dr = np.empty_like(dt)
    for i, r in enumerate(rotations):
        dr[i] = np.degrees(Rotation.from_matrix(r.T @ rotations).magnitude())
    neighbors = (dt <= policy['translation_m']) & (dr <= policy['rotation_deg'])
    counts = neighbors.sum(1)
    # Minimize distance among equally supported candidates; stable deterministic tie-break.
    costs = np.mean(dt / policy['translation_m'] + dr / policy['rotation_deg'], axis=1)
    candidates = range(len(samples))
    if reference is not None:
        # Compare all current measurements against all seven locked poses.
        # The older poses inform the choice but are never planning targets.
        distances = np.linalg.norm(xyz[:,None]-reference[None,:,:3,3],axis=2)
        rel = rotations.transpose(0,2,1)[:,None] @ reference[None,:,:3,:3]
        angles = np.degrees(Rotation.from_matrix(rel.reshape(-1,3,3)).magnitude()).reshape(distances.shape)
        compatible = (distances <= policy['translation_m']) & (angles <= policy['rotation_deg'])
        if not compatible.any():
            raise RuntimeError('当前 ICP 与锁定时的位置或朝向不符，取消预对准')
        if not compatible.all():
            raise ValueError('latest_measurement_disagrees_with_lock')
        costs += np.mean(distances / policy['translation_m'] + angles / policy['rotation_deg'], axis=1)
        candidates = np.flatnonzero(stamps >= fresh_after)
        if not len(candidates):
            raise ValueError('waiting_for_new_fresh_measurement')
    index = min(candidates, key=lambda i: (-counts[i], costs[i]))
    ids = np.flatnonzero(neighbors[index])
    if len(ids) < policy['min_samples'] or len(ids) / len(samples) < policy['min_fraction']:
        raise ValueError('multiple_pose_clusters_or_too_many_outliers')
    if stamps[ids[-1]] - stamps[ids[0]] < policy['min_span_s']:
        raise ValueError('inlier_span_too_short')
    method = 'measured_pose_medoid'
    if (recover_rotation and len(ids) == len(samples) and dt.max() <= policy['translation_m']
            and dr.max() > policy['rotation_deg'] and np.diff(stamps).max() <= .35):
        # A few older roll spikes can bracket an otherwise stable pose. Require
        # a real central frame supported by ALL poses at the normal limit and
        # by >=85% at half the angular limit. Never trim the start or fresh tail.
        age = stamps[-1] - stamps
        tail = min(len(samples) - policy['min_samples'],
                   np.flatnonzero(age >= policy['min_span_s'])[-1])
        compact = dr <= policy['rotation_deg'] / 2
        support = compact.sum(1)
        eligible = np.flatnonzero(neighbors.all(1) & compact[:,0] & compact[:,tail:].all(1)
                                  & (age <= policy['min_span_s'])
                                  & (support >= policy['min_samples'])
                                  & (support >= len(samples) * policy['min_fraction']))
        if len(eligible):
            index = min(eligible, key=lambda i: (-support[i], costs[i]))
            ids = np.flatnonzero(compact[index])
            method = 'measured_angular_core'
    if dt[np.ix_(ids,ids)].max() > policy['translation_m'] or dr[np.ix_(ids,ids)].max() > policy['rotation_deg']:
        raise ValueError('pose_spread_or_drift_too_large')
    if len(samples)-1 not in ids:
        raise ValueError('latest_measurement_disagrees_with_cluster')
    return samples[index], dict(total_samples=len(samples), inlier_samples=len(ids),
        rejected_samples=len(samples)-len(ids), span_s=float(stamps[-1]-stamps[0]),
        inlier_span_s=float(stamps[ids[-1]]-stamps[ids[0]]),
        translation_spread_mm=float(dt[np.ix_(ids,ids)].max()*1000),
        rotation_spread_deg=float(dr[np.ix_(ids,ids)].max()),
        selected_measurement_time=float(stamps[index]), latest_measurement_time=float(stamps[-1]),
        method=method, policy=policy)


def matches_camera_lock(anchor, value):
    current = matrix(value)
    policy = POLICIES['camera']
    angle = np.degrees(Rotation.from_matrix(anchor[:3,:3].T @ current[:3,:3]).magnitude())
    return (np.linalg.norm(current[:3,3]-anchor[:3,3]) <= policy['translation_m']
            and angle <= policy['rotation_deg'])


class CameraHandoff:
    """A lock is a reference, never a cached target. Use only the latest continuous live window."""
    def __init__(self, scan, pose_path):
        from view_scan import lock_source
        self.scan = scan
        self.source = lock_source(scan)
        self.pose_path = pose_path
        self.feed = pose_path.with_name('view_observation.json')
        self.version = self.last_at = None
        self.started = time.time()
        self.by_frames = self.source['phase'] == 2 and scan.get('lock_by_frames') is True
        rows = [dict(stamp=r['at'], matrix=r['matrix']) for r in scan['lock_samples']]
        self.interval = LIVE_CHECK['window_s'] if self.by_frames else .35
        if (not rows or rows[-1]['stamp'] != scan['lock_at'] or
                any(b['stamp']-a['stamp'] > self.interval for a,b in zip(rows, rows[1:]))):
            raise RuntimeError('ICP 锁定记录与停点不符')
        self.since = rows[0]['stamp']
        if self.by_frames and (len(rows) != OBSERVATION['min_samples'] or
                              scan['lock_at']-self.since > OBSERVATION['window_s']):
            raise RuntimeError('观察位锁定记录的帧数或时间不符')
        anchor,_ = select(rows, OBSERVATION if self.by_frames else dict(POLICIES['camera'], min_span_s=.7))
        self.anchor = matrix(anchor['matrix'])
        if self.by_frames:
            self.reference = np.asarray([r['matrix'] for r in rows], float)

    def read(self, *, recheck=None):
        from view_scan import check_home_jitter
        st = self.feed.stat()
        key = (st.st_ino, st.st_mtime_ns, st.st_size)
        if recheck is None and key == self.version:
            return None
        packet = json.loads(self.feed.read_text())
        self.version = key
        frames = packet['frames']
        phase = self.source['phase']
        if (packet['invocation'] != self.source['invocation'] or packet['pid'] != self.source['pid']
                or not frames or frames[-1]['phase'] != phase):
            raise RuntimeError('相机任务、进程或停点已变更')
        row = next((r for r in reversed(frames) if r['processed']), None)
        if row is None or (recheck is None and row['at'] == self.last_at):
            return None
        now = time.monotonic()
        if (row['phase'] != phase or not 0 <= now-row['at'] <= .4
                or not frames[-1]['clear'] or not frames[-1]['coverage']):
            raise ValueError('invalid_visual:深度过期或覆盖不足')
        if self.last_at is not None and row['at'] < self.last_at:
            raise RuntimeError('ICP 交接画面时间倒退')
        previous = self.last_at if recheck is not None else None
        self.last_at = row['at']
        d = json.loads(self.pose_path.read_text())
        if d.get('scan_source') != self.source:
            raise RuntimeError('预对准测量与本次锁定来源不符')
        # The pose file is published just before the ring. Never mix adjacent frames.
        if d['frame_acquisition_time'] != row['acquisition_time']:
            return None
        check_home_jitter(self.scan, frames, self.anchor)
        if (not d['pose_valid'] or not d['pose_fresh'] or d['quality_level'] != 'full_geometry'
                or d['planning_ready'] is not False or d['measurement_time'] != row['acquisition_time']
                or d['T_camera_from_socket_raw'] != row['full']):
            raise ValueError('invalid_visual:当前帧未取得完整 ICP 测量')
        history = []
        wall = time.time()
        if self.by_frames:
            frames, self.depth_gaps = observation_group(frames, self.scan['lock_at'], LIVE_CHECK,
                                                        through=previous)
            if not frames or frames[-1]['at'] != row['at']:
                raise ValueError('invalid_visual:等待新实测复核已锁定的观察位')
            if recheck is not None and not any(r['at'] == previous and
                    r['acquisition_time'] == recheck['stamp'] and r['full'] == recheck['matrix'] for r in frames):
                raise ValueError('invalid_visual:静止复核期间相机测量不连续')
        newer = None
        common = {k:d[k] for k in ('scan_source', 'quality_level', 'pose_valid', 'pose_fresh',
                                    'planning_ready', 'planning_block_reason')}
        for r in reversed(frames):
            if (r['phase'] != phase or r['at'] < self.since or not r['clear'] or not r['coverage']
                    or not r['scan']):
                break
            if not r['processed']:
                if r['full'] is not None or r['pending']:
                    break
                continue
            stamp = r['acquisition_time']
            if (r['full'] is None or r['pending'] or r['at'] != r['pair_at']
                    or (not self.by_frames and stamp < self.started and wall-stamp > 1.)
                    or (newer and not (0 < newer['at']-r['at'] <= self.interval
                            and 0 < newer['acquisition_time']-stamp <= self.interval
                            and all(a > b for a,b in zip(newer['number'],r['number']))))):
                break
            # Only flags common to all confirmed full-geometry frames are shared.
            payload = d if not history else dict(common, measurement_time=stamp, frame_acquisition_time=stamp,
                T_camera_from_socket_raw=r['full'], fitness=r['fitness'], rmse_m=r['rmse_m'])
            history.append(dict(stamp=stamp, matrix=r['full'], payload=payload))
            newer = r
        if not history:
            raise ValueError('invalid_visual:没有同一停点的连续有效测量')
        return history[::-1]

    def home_target(self, samples, policy, recover_rotation, since):
        # Check the medoid and the newest inlier separately. A single bad
        # tail should wait for a fresh frame, not invalidate the whole lock.
        chosen, stats = select(samples, policy, recover_rotation=recover_rotation)
        latest = samples[-1]
        self.verify(chosen, latest, policy)
        if chosen['stamp'] < since:
            # select() already requires the newest measurement to be an inlier.
            chosen = latest
            stats.update(selected_measurement_time=chosen['stamp'], method='fresh_home_inlier')
        return chosen, stats

    def verify(self, chosen, latest, policy):
        if (self.by_frames or chosen['stamp'] < self.started) and not 0 <= time.time()-chosen['stamp'] <= 1.:
            raise ValueError('waiting_for_new_fresh_measurement')
        for sample in (chosen, latest):
            if not matches_camera_lock(self.anchor, sample['matrix']):
                if sample is chosen:
                    raise RuntimeError('当前 ICP 与锁定时的位置或朝向不符，取消预对准')
                # The cluster still agrees. Wait for the next actual frame within
                # collect's original deadline. Never use this outlier to advance.
                raise ValueError('latest_measurement_disagrees_with_lock')


def collect(reader, stage, report_path, *, handoff=None, confirm_stationary=None, on_first=None):
    policy = POLICIES[stage].copy()
    if stage == 'camera' and os.environ.get('CHARGE_TEST_ICP') == '1':
        policy['min_span_s'] = 0.7
    panel_test = os.environ.get('CHARGE_SCAN_TEST') == '1'
    recover_rotation = panel_test and stage == 'camera' and os.environ.get('CHARGE_TEST_ICP') == '1'
    started = time.time(); deadline = time.monotonic()+policy['timeout_s']
    samples = []; seen = set(); last_error = 'waiting_for_measurements'; last_seen = None
    if handoff is not None and handoff.by_frames:
        policy = LIVE_CHECK.copy()
        recover_rotation = False
        print('[稳定取值] 观察位已锁定，用新实测核对原七帧，不重复锁定。', flush=True)
    else:
        print(f"[稳定取值] {stage}: 等待至少{policy['min_samples']}个不同测量，跨度至少{policy['min_span_s']}秒", flush=True)
    while time.monotonic() < deadline:
        try:
            if handoff is None:
                sample = reader()
            else:
                window = handoff.read()
                if window is None:
                    time.sleep(.03)
                    continue
                sample = window[-1]
            stamp = sample['stamp']
            if isinstance(stamp, bool) or not isinstance(stamp, (int,float)) or not math.isfinite(stamp):
                raise ValueError('invalid_measurement_time')
            now = time.time()
            if stamp < started or not 0 <= now-stamp <= 1.0:
                raise ValueError('waiting_for_new_fresh_measurement')
            matrix(sample['matrix'])
            if last_seen is None and on_first is not None:
                on_first(sample)
            if panel_test and stamp in seen:
                # Re-reading the same published measurement cannot improve a failed window.
                time.sleep(.03)
                continue
            if stamp not in seen:
                if last_seen is not None and stamp <= last_seen:
                    raise ValueError('measurement_clock_reversed')
                seen.add(stamp); last_seen=stamp
                if handoff is not None:
                    samples = window
                else:
                    samples.append(sample)
            samples = [s for s in samples if stamp-s['stamp'] <= policy['window_s']]
            if handoff is None:
                chosen, stats = select(samples, policy, recover_rotation=recover_rotation)
            elif handoff.by_frames:
                # The pair is bounded by acquisition spacing. Only candidates for
                # the actual target also need to be fresh at delivery.
                chosen, stats = select(samples, policy, reference=handoff.reference,
                                       fresh_after=max(math.nextafter(started, math.inf), now-1.))
            else:
                chosen, stats = handoff.home_target(samples, policy, recover_rotation, started)
            if handoff is not None:
                if confirm_stationary is not None:
                    confirm_stationary()
                    if not 0 <= time.time()-chosen['stamp'] <= 1.:
                        raise ValueError('waiting_for_new_fresh_measurement')
                    # Re-read both files even if the ring hasn't changed: the
                    # next pose can already be published ahead of its ring entry.
                    updated = handoff.read(recheck=sample)
                    if updated is None:
                        raise ValueError('invalid_visual:静止复核时相机与位姿不同步')
                    if updated[-1]['stamp'] == stamp and updated[-1]['matrix'] != sample['matrix']:
                        raise RuntimeError('同一帧的 ICP 位姿已改变，取消预对准')
                    if updated[-1]['stamp'] < stamp:
                        raise RuntimeError('ICP 复核测量时间倒退')
                    if handoff.by_frames and updated != samples:
                        reference = np.concatenate((handoff.reference, [s['matrix'] for s in samples]))
                        samples = updated
                        chosen, stats = select(samples, policy, reference=reference,
                                               fresh_after=math.nextafter(stamp, math.inf))
                    elif not handoff.by_frames and updated[-1]['stamp'] > stamp:
                        samples = updated
                        chosen, stats = handoff.home_target(samples, policy, recover_rotation,
                                                           math.nextafter(stamp, math.inf))
                now, mono = time.time(), time.monotonic()
                if (not 0 <= now-samples[-1]['stamp'] <= now-chosen['stamp'] <= 1.
                        or not 0 <= mono-handoff.last_at <= .4 or mono >= deadline):
                    raise ValueError('waiting_for_new_fresh_measurement')
                stats['handoff_samples'] = sum(s['stamp'] < started for s in samples)
                if handoff.by_frames:
                    stats['depth_gaps'] = handoff.depth_gaps
                    stats['lock_reference_samples'] = len(handoff.reference)
            if stats['method'] == 'measured_angular_core':
                print('[ICP] 较早的角度跳变已剔除，首帧和最近连续测量均通过复核。', flush=True)
            atomic_json(report_path, dict(status='accepted', stage=stage, selected_at=now,
                statistics=stats, selected=chosen, samples=samples))
            print(f"[稳定取值通过] {stats['inlier_samples']}/{stats['total_samples']}帧，位置极差{stats['translation_spread_mm']:.3f}mm，方向极差{stats['rotation_spread_deg']:.3f}度", flush=True)
            return chosen, stats
        except (OSError, ValueError, KeyError, TypeError) as error:
            last_error = str(error)
            # Invalid or unavailable observations break the window; insufficient
            # sample count/spread simply waits for subsequent fresh measurements.
            if last_error in ('invalid_measurement_time','measurement_clock_reversed','Invalid rigid transform') or isinstance(error,(OSError,KeyError,TypeError)) or last_error.startswith(('invalid_visual:', 'invalid_request:')):
                samples=[]
        time.sleep(0.03)
    atomic_json(report_path, dict(status='refused', stage=stage, reason=last_error,
        policy=policy, samples=samples, requested_at=started))
    raise RuntimeError('稳定取值失败：'+last_error+'；保持静止并等待视觉有效后重新规划')
