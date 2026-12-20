"""Plan only. Fixed-orientation translations in the initial camera frame, from home.

The sampled MoveIt checks cover its planning scene. They cannot establish
physical clearance of the camera, gun body or cable in the TCP blind spot.
"""
import hashlib
import io
import math
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

import gun_pose_validation as gun
from insertion_geometry import seeded_cartesian_path, segment_samples


NAMES = ['joint%d' % i for i in range(1, 7)]
ROOT = Path('/home/nvidia')
HOME = ROOT / 'nova2_tools/initial_arm_pose.yaml'
HAND = ROOT / 'charging_robot_tools/calibration/hand_eye_calibration_result_ros_24mm.npz'
URDF = ROOT / 'nova2_ros2_ws/src/dobot_ros2_v4/dobot_rviz/urdf/nova2_robot.urdf'
# Camera X right, Y down, Z forward (mm). A tilted camera needs extra
# compensation in Y to raise the tool. Each entry is a complete, single move.
# Ordered farthest first. Each offset has its own J2/J3 excursion limits
# from the actual start (degrees). The original eight paths keep 18/18.
_SCAN_LIMITS = {
    'left': {
        (-40,-36,130): (31,36), (-40,-34,120): (30,34), (-40,-32,110): (28,32),
        (-40,-29,100): (26,29), (-40,-27,90): (25,27), (-40,-25,80): (23,25),
        (-40,-23,70): (21,23), (-40,-21,60): (20,21), (-40,-18,50): (18,18),
    },
    'forward': {
        (0,-46,130): (26,33), (0,-44,120): (25,30), (0,-42,110): (23,28),
        (0,-39,100): (21,25), (0,-37,90): (19,23), (0,-35,80): (18,21),
        (0,-33,70): (18,18), (0,-29,60): (18,18), (0,-24,50): (18,18),
    },
    'right': {
        (40,-50,130): (24,30), (40,-50,120): (21,27), (40,-50,110): (19,25),
        (40,-50,100): (18,23), (40,-50,90): (18,21), (40,-50,80): (18,18),
        (40,-40,70): (18,18), (40,-32,60): (18,18), (40,-24,50): (18,18),
    },
}
SCAN_STOPS = {direction: tuple(rows) for direction, rows in _SCAN_LIMITS.items()}


def _checked(path, expected):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected:
        raise RuntimeError('观察标定或模型文件版本不符 ' + path.name)
    return raw


def _model(active_xml):
    # Compare the live MoveIt chain against the archived source, not a guess at wrap limits.
    source = ElementTree.fromstring(_checked(URDF, '8bb87a5cca0f215f0e4b996d32beffcc210f2bb31d9b6e28e058ea10997be652'))
    active = ElementTree.fromstring(active_xml)
    key = "joint[@name='dummy_joint']"
    ref, live = source.find(key), active.findall(key)
    if (len(live) != 1 or live[0].attrib != ref.attrib or
            {t.tag: t.attrib for t in live[0]} != {t.tag: t.attrib for t in ref}):
        raise RuntimeError('MoveIt 基座模型不一致 dummy_joint')
    for link in source.findall('link'):
        if link.find('collision') is None:
            continue
        key = "link[@name='%s']/collision/" % link.get('name')
        if any(active.find(key+t) is None or active.find(key+t).attrib != source.find(key+t).attrib
               for t in ('origin', 'geometry/mesh')):
            raise RuntimeError('MoveIt 碰撞模型不一致 ' + link.get('name'))
    limits = []
    for name in NAMES:
        key = "joint[@name='%s']" % name
        ref, live = source.find(key), active.find(key)
        if (live is None or live.get('type') != 'revolute' or
                any(live.find(t) is None or live.find(t).attrib != ref.find(t).attrib
                    for t in ('parent', 'child', 'origin', 'axis', 'limit'))):
            raise RuntimeError('MoveIt 关节模型不一致 ' + name)
        limit = live.find('limit')
        limits.append([float(limit.get(k)) for k in ('lower', 'upper')])
    _checked(Path(gun.__file__), '20a832055d6b003fd55ff028aa382aaaf71643a31338210bc981b68a751e133f')
    home = yaml.safe_load(_checked(HOME, '0563c4810d2b6dee62640bed0b12bc2441ba11fda22b940f6b22200e9bd9f29a'))
    raw = _checked(HAND, 'a9b0dfae67032d12a378e84c39688c7cebf7367d6d3ad36690cf971737d7a9e4')
    hand = np.eye(4)
    with np.load(io.BytesIO(raw), allow_pickle=False) as cal:
        hand[:3, :3] = cal['R_cam2gripper']
        hand[:3, 3] = cal['t_cam2gripper'].ravel()/1000.
    return np.array([home['initial_arm_pose'][name] for name in NAMES]), np.array(limits).T, gun.matrix(hand)


def _point(q, ns):
    sec, nanosec = divmod(ns, 10**9)
    return dict(positions=q.tolist(), velocities=[], accelerations=[],
                time_from_start=dict(sec=sec, nanosec=nanosec))


def plan_view(n, distance_mm, *, axis_name='forward', vector_mm=None):
    """Return an in-memory trajectory plus sampled FK metrics. No dispatch or file output."""
    choices = {'forward': (10, 20), 'left': (12,), 'right': (12,), 'center': (50,)}
    if (type(axis_name) is not str or type(distance_mm) not in (int, float)
            or distance_mm not in choices.get(axis_name, ())):
        raise ValueError('仅允许已定义的观察方向与距离')
    center = axis_name=='center'
    if center:
        vector = np.asarray(vector_mm,float)
        if (vector.shape!=(3,) or not np.isfinite(vector).all() or vector[2]!=50
                or abs(vector[0])>45 or abs(vector[1])>20 or math.hypot(*vector[:2])>46):
            raise ValueError('居中观察向量超出范围')
        distance_mm = float(np.linalg.norm(vector))
    elif vector_mm is not None:
        raise ValueError('单轴观察不接受额外位移')
    if not center:
        vector = np.array({'forward':(0,0,1),'left':(-1,0,0),'right':(1,0,0)}[axis_name])*distance_mm
    result, = _plan(n, [vector], 18 if center else 10)
    return dict(result, axis_name=axis_name, vector_mm=vector_mm)


def plan_scan(n, direction, offset):
    """Plan one fixed observation from home, never an arbitrary image-derived target."""
    if offset not in SCAN_STOPS.get(direction, ()):
        raise ValueError('未选择预设观察位')
    j2, j3 = _SCAN_LIMITS[direction][offset]
    plan, = _plan(n, [offset], (18, j2, j3, 18, 18, 18), scan=True)
    return plan


def _plan(n, targets, cap_deg, scan=False):
    from moveit_msgs.srv import GetPositionIK, GetStateValidity
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters

    client = n.create_client(GetParameters, '/move_group/get_parameters')
    try:
        req = GetParameters.Request()
        req.names = ['robot_description', 'allow_trajectory_execution']
        values = n.call(client, req).values
        if (len(values) != 2 or values[1].type != ParameterType.PARAMETER_BOOL
                or values[1].bool_value is not False):
            raise RuntimeError('未确认 MoveIt 已关闭轨迹执行')
        model = values[0].string_value
    finally:
        n.destroy_client(client)
    home, bounds, hand = _model(model)
    def read_home():
        q = np.array(n.current(), float)
        if q.shape != (6,) or not np.isfinite(q).all() or np.max(abs(q-home)) >= math.radians(1)-1e-12:
            raise RuntimeError('观察只允许从收拢 home 开始，所有关节偏差须小于 1°')
        return q

    q0 = read_home()
    excursion = np.radians(cap_deg)

    def check(q):
        if (not np.isfinite(q).all() or np.any(q < bounds[0]) or np.any(q > bounds[1])):
            raise RuntimeError('观察关节超限或无效')
        if (scan or cap_deg == 18) and np.min(abs(bounds-q)) < math.radians(5):
            raise RuntimeError('居中观察离关节限位不足 5°')
        if scan and (abs(q[2]) >= math.radians(156) or abs(q[2]) > abs(q0[2])+1e-8):
            raise RuntimeError('固定扫描不能向第三关节限位靠近')
        req = GetStateValidity.Request()
        req.group_name = 'nova2_group'
        req.robot_state.is_diff = True
        req.robot_state.joint_state.name = NAMES
        req.robot_state.joint_state.position = q.tolist()
        if not n.call(validity, req).valid:
            raise RuntimeError('观察路径采样碰撞或状态无效')
        return gun.matrix(n.pose(q, NAMES, raw=True))

    def solve(distance, seed):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name = 'nova2_group', 'Link6'
        r.avoid_collisions, r.timeout.sec = True, 1
        r.robot_state.is_diff = True
        r.robot_state.joint_state.name = NAMES
        r.robot_state.joint_state.position = seed.tolist()
        r.pose_stamped.header.frame_id = 'base_link'
        p = r.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = map(float, leg_start[:3, 3] + axis*distance)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, quat)
        res = n.call(n.ik, req)
        if res.error_code.val != 1:
            raise RuntimeError('观察碰撞检查逆解失败，位置 %.1f mm' % (distance*1000))
        state = res.solution.joint_state
        if len(state.name) != 6 or len(state.position) != 6 or set(state.name) != set(NAMES):
            raise RuntimeError('观察 IK 关节名或数量错误')
        q = np.array([state.position[state.name.index(k)] for k in NAMES], float)
        if np.max(abs(q-seed)) > math.radians(1) or np.any(abs(q-q0) > excursion):
            raise RuntimeError('观察路径关节跳变或偏离收拢位过大')
        return q

    validity = n.create_client(GetStateValidity, '/check_state_validity')
    try:
        link0 = check(q0)
        rotation = (link0 @ hand)[:3, :3]
        quat = Rotation.from_matrix(link0[:3, :3]).as_quat()
        seed, leg_start = q0, link0
        results = []
        for target in targets:
            # Aim at absolute offsets from home. Never compound IK end-point errors.
            delta = rotation @ np.asarray(target) + 1000*(link0[:3,3]-leg_start[:3,3])
            distance_mm = float(np.linalg.norm(delta))
            axis = delta/distance_mm
            if scan:
                # The diagonal may exceed the insertion helper's 80 mm cap.
                # Keep insertion unchanged. Sample this preset at <=1 mm
                # with the same seeded IK, joint limits and swept FK checks.
                steps = math.ceil(distance_mm)
                path = [seed.copy()]
                for i in range(1, steps+1):
                    point = solve(distance_mm*i/(1000*steps), path[-1])
                    if not np.isfinite(point).all():
                        raise RuntimeError('观察逆解含无效关节值')
                    path.append(point)
            else:
                path = seeded_cartesian_path(seed, distance_mm/1000., solve)
            result = _verify(path, leg_start, check, hand, axis, bounds, distance_mm, scan=scan)
            result['path_validation']['max_delta_deg_by_joint'] = np.degrees(np.max(abs(np.array(path)-q0),axis=0)).tolist()
            result['joint_change_limit_deg'] = cap_deg
            if scan:
                result['home_offset_mm'] = list(target)
                result['base_offset_mm'] = delta.tolist()
            results.append(result)
            seed = path[-1]
            leg_start = check(seed)
    finally:
        n.destroy_client(validity)
    if np.max(abs(read_home()-q0)) > math.radians(.1):
        raise RuntimeError('规划期间实际关节改变，请保持静止')
    return results


def _verify(path, link0, check, hand, axis, bounds, distance_mm, *, scan=False):
    # The adapter streams linear joint chords. Inspect their interiors as well as IK endpoints.
    def centers(link):
        return 1000*np.array([(link @ hand)[:3, 3], gun.tcp_from_link6(link)[:3, 3]])

    origin = previous = centers(link0)
    previous_along = np.zeros(2)
    points = [_point(path[0], 0)]
    ns, count = 0, 1
    max_side = max_angle = max_speed = 0.
    for i, (a, b) in enumerate(zip(path, path[1:])):
        step = float(np.max(abs(b-a)))
        if step == 0:
            raise RuntimeError('观察路径出现重复关节点')
        # Ramp the first and last millimetres; bound both camera and nominal TCP speed.
        # Only the middle of a fixed observation changes. Keep the original
        # approach to the last 16 samples, and all non-scan timing.
        cap = 11. if scan and 5 <= i < len(path)-17 else 10.
        cap = min(cap, 3. + 2.*min(i, len(path)-2-i))
        last_fraction = peak = 0.
        for q in segment_samples(a, b):
            fraction = float(np.max(abs(q-a)) / step)
            link = check(q)
            positions = centers(link)
            delta = positions-origin
            along = delta @ axis
            lateral = float(np.max(np.linalg.norm(delta-np.outer(along, axis), axis=1)))
            angle = math.degrees(Rotation.from_matrix(link0[:3, :3].T @ link[:3, :3]).magnitude())
            target = (i+fraction)*distance_mm/(len(path)-1)
            if (lateral > .1 or angle > .1 or np.max(abs(along-target)) > .1 or
                    np.any(along <= previous_along)):
                raise RuntimeError('观察 FK 未沿所选方向单调移动或姿态变化过大')
            max_side = max(max_side, lateral)
            max_angle = max(max_angle, angle)
            peak = max(peak, float(np.max(np.linalg.norm(positions-previous, axis=1)))/(fraction-last_fraction))
            previous, previous_along, last_fraction = positions, along, fraction
            count += 1
        duration = math.ceil(1e9*max(1./cap, peak/cap, step/math.radians(10)))
        max_speed = max(max_speed, peak*1e9/duration)
        ns += duration
        points.append(_point(b, ns))
    metrics = dict(sample_count=count, camera_along_mm=float(previous_along[0]),
                   gun_along_mm=float(previous_along[1]), max_lateral_mm=max_side,
                   max_rotation_deg=max_angle, max_speed_mm_s=max_speed,
                   min_joint_limit_margin_deg=math.degrees(np.min(abs(np.array(path)[:, None, :]-bounds))))
    return dict(joint_names=NAMES.copy(), points=points, distance_mm=distance_mm,
                duration_s=ns/1e9, path_validation=metrics)
