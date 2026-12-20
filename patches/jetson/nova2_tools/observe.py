"""Observation advice only. Neither a grasp pose nor a motion authorization."""
from dataclasses import dataclass
from math import isfinite, hypot, tan, radians


@dataclass(frozen=True)
class Scene:
    z_mm: float  # measured plate, not the lip or a rejected ICP pose
    cx: float
    cy: float
    tilt_x: float
    tilt_y: float
    weak_rim: bool
    stable_lock: bool = False
    visible: bool = True
    complete: bool = True
    unique: bool = True
    stationary: bool = True
    fresh: bool = True
    measured: bool = True
    occluded: bool = False
    attempts: int = 0
    improved: bool = True
    prior_pending: bool = False
    segment_verified: bool = False


def decide(s):
    def advice(choice, reason, distance_mm=0):
        return dict(choice=choice, reason=reason, distance_mm=distance_mm, executable=False)

    if s.prior_pending:
        return advice('invalidate', '旧计划仍在，须结束旧流程后重新采集')
    if not (s.fresh and s.stationary and s.unique and s.visible and s.complete and
            s.measured and not s.occluded):
        return advice('hold', '画面或测量不完整、存在遮挡或物体仍在移动')
    if (not all(isfinite(v) for v in (s.z_mm, s.cx, s.cy, s.tilt_x, s.tilt_y))
            or type(s.attempts) is not int or s.attempts < 0 or
            not (135 < s.z_mm < 500 and 0 <= s.cx < 640 and 0 <= s.cy < 480)):
        return advice('hold', '超出测量范围')
    if s.stable_lock:
        return advice('normal', '完整位姿已锁定，无需靠近')
    if s.attempts >= 2 or (s.attempts and not s.improved):
        return advice('hold', '达到尝试上限或未见改善')
    if not s.weak_rim:
        return advice('hold', '不能确认是口沿深度不足')
    # Require a central target and space for a projected 82 mm observation
    # box after the move. The offset grows with a forward translation.
    after = s.z_mm - 15 - 20
    scale = (after+20)/after if after > 0 else 1.
    u, v = 324 + (s.cx-324)*scale, 246 + (s.cy-246)*scale
    if (abs(u-324) > 136 or abs(v-246) > 100 or
            min(u, v, 639-u, 479-v) < 608*41/max(1, after)+24):
        return advice('recenter', '目标偏边，超出小步取景范围')
    if hypot(s.tilt_x, s.tilt_y) > 12:
        return advice('angle', '斜视角较大，需要另选视角，本版不转腕')
    if not 335 <= s.z_mm <= 450:
        return advice('hold', '超出本次远距观察试验区间')
    return advice('closer', '安装面可测，口沿不足，仅评估一次短距离观察',
                  20 if s.z_mm >= 360 else 10)


def summarize(rows):
    """Only consider the last continuous set of actual observations at rest."""
    from statistics import median
    from stable_pose_selection import select, POLICIES
    if not rows:
        return None
    latest = rows[-1]
    field = 'full' if latest['full'] is not None else 'coarse'
    samples = []
    for row in reversed(rows):
        if (row[field] is None or (field == 'coarse' and not row['clear']) or
                (samples and not 0 < samples[-1]['at']-row['at'] <= .35)):
            break
        samples.append(row)
        if latest['at']-row['at'] >= .7 and len(samples) >= 6:
            break
    if len(samples) < 6 or latest['at']-samples[-1]['at'] < .7:
        return None
    if field == 'full':
        try:
            _, stats = select([dict(stamp=r['at'], matrix=r['full']) for r in reversed(samples)],
                              dict(POLICIES['camera'], min_span_s=.7))
        except ValueError:
            return None
        return dict(choice='normal', executable=False, reason='当前完整位姿已锁定，无需观察移动', stats=stats)
    evidence = [r['coarse'] for r in samples]
    values = {}
    for key, limit in [('cx',5.), ('cy',5.), ('z_mm',3.), ('tilt_x',3.), ('tilt_y',3.)]:
        column = [x[key] for x in evidence]
        if not all(isfinite(a) for a in column) or max(column)-min(column) > limit:
            return None
        values[key] = median(column)
    decision = decide(Scene(**values, weak_rim=all(x['weak_rim'] is True for x in evidence)))
    if decision['choice'] == 'closer':
        column = [x['black_u'] for x in evidence]
        if not all(isfinite(a) for a in column) or max(column)-min(column)>5:
            return None
        u = median(column)
        if abs(u-values['cx']) > 10:
            return None
        decision['black_u'] = u
        decision['axis'] = 'forward'
        if min(abs(u-324),abs(values['cx']-324)) >= 95:
            direction = 'right' if u > 324 else 'left'
            decision.update(axis=direction, distance_mm=12)
            decision.update(choice='recenter', reason='先尝试让黑色口心向画面中间靠拢')
    result = dict(decision, **values, bbox=latest['bbox'], rim=median(x['rim'] for x in evidence),
                  n=len(samples), span_s=latest['at']-samples[-1]['at'])
    if latest.get('optics') and all(r.get('nearest_mm') is not None for r in samples):
        result.update(optics=latest['optics'], nearest_mm=min(r['nearest_mm'] for r in samples))
    return result


def center_view(s):
    """Use measured lip coordinates in the current optical frame. No wrist rotation."""
    if not s or 'axis' not in s or s['z_mm'] < 360 or 'optics' not in s:
        return s
    if s['nearest_mm'] < 300:
        return dict(choice='hold', reason='画面近处不足 300 mm，不能确认前移空间')
    fx,fy,u0,v0 = s['optics']
    # The D-shaped lip stands 15 mm in front of the measured mounting plane.
    lip = s['z_mm'] - 15/hypot(1, tan(radians(s['tilt_x'])), tan(radians(s['tilt_y'])))
    dx,dy = round((s['cx']-u0)*lip/fx,1),round((s['cy']-v0)*lip/fy,1)
    if abs(dx)>45 or abs(dy)>20 or hypot(dx,dy)>46:
        return s  # Keep the original short single-axis suggestion outside this envelope.
    return dict(s, choice='center', axis='center', distance_mm=50, vector_mm=[dx,dy,50],
                lip_depth_mm=lip, reason='用当前口心和深度计算居中方向，保持姿态，直线前移 50 mm')
