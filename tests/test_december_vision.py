"""Synthetic image and pose checks for the Jetson patches. No devices or ROS."""
import importlib.util
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
PATCH = ROOT / 'patches/jetson'
V3 = Path('charging_socket_vision/pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3')


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, PATCH / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


flat = load(Path('charging_socket_vision/test_vision_1217/flat_seed.py'))
poses = load(Path('nova2_tools/stable_pose_selection.py'))
pnp = load(V3 / 'socket_pnp.py')
# The archived timing tests import a different live_core in the same process.
with patch.dict(sys.modules, {'socket_pnp': pnp}):
    core = sys.modules['live_core'] = load(V3 / 'live_core.py')
    live = load(V3 / 'run_live.py')


class IcpTests(unittest.TestCase):
    def test_flat_lip_corrects_only_roll_with_a_signed_edge(self):
        k = np.array([[600., 0., 80.], [0., 600., 80.], [0., 0., 1.]])
        y = np.indices((160, 160))[0]
        gray = np.uint8(25 + 125 * np.clip(80.5 - y - 600 * .0188 / .28, 0, 1))
        face = np.diag([1., -1., -1.])
        seed = np.eye(4)
        seed[2, 3] = .28
        frame = dict(source='projected_layers', initial_failure='No opposite frame-edge hypotheses')
        for bias in (-4, 4):
            seed[:3, :3] = face @ Rotation.from_euler('z', bias, degrees=True).as_matrix()
            fit = flat.tracking_start(seed, frame, {}, {'gray': gray}, k)
            error = Rotation.from_matrix(fit[:3, :3].T @ face).magnitude()
            self.assertLess(np.degrees(error), .4)
            np.testing.assert_array_equal(fit[:, 2:], seed[:, 2:])
            self.assertIs(flat.corrected_seed(255 - gray, k, seed), seed)
            self.assertIs(flat.tracking_start(seed, frame, {'source': 'image_edges'}, {}, k), seed)

    def test_rotation_recovery_preserves_first_and_recent_measurements(self):
        policy = dict(poses.POLICIES['camera'], min_span_s=.7)
        rows = [dict(stamp=i * .14, matrix=np.eye(4)) for i in range(21)]
        for index, angle in ((3, -2), (5, 2)):
            rows[index]['matrix'][:3, :3] = Rotation.from_euler('z', angle, degrees=True).as_matrix()
        with self.assertRaisesRegex(ValueError, 'pose_spread'):
            poses.select(rows, policy)
        chosen, stats = poses.select(rows, policy, recover_rotation=True)
        self.assertEqual((stats['method'], stats['inlier_samples']), ('measured_angular_core', 19))
        self.assertTrue(any(chosen is row for row in rows))
        for i in (0, 18, 20):
            bad = rows.copy()
            bad[i] = dict(rows[i], matrix=rows[3]['matrix'])
            with self.assertRaises(ValueError):
                poses.select(bad, policy, recover_rotation=True)
        with self.assertRaises(ValueError):
            poses.select(rows[:8] + rows[12:], policy, recover_rotation=True)


class V3Tests(unittest.TestCase):
    camera = dict(width=640, height=480, fx=600., fy=600., cx=320., cy=240., distortion_model='none')
    cfg = pnp.load_config(ROOT / 'robot_originals' / V3 / 'pnp_near.json')
    settings = json.loads((ROOT / 'robot_originals' / V3 / 'live_settings.json').read_text())

    def features(self, yaw, depth=.14):
        # Tilt the socket around the plane of the seven features.
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler('xyz', [178, 4, 0], degrees=True).as_matrix()
        t[:3, :3] = t[:3, :3] @ Rotation.from_euler('y', yaw, degrees=True).as_matrix()
        t[:3, 3] = [0., 0., depth + .0075] + .0075 * t[:3, 2]
        return pnp.project(self.cfg['feature_points_socket_m'], t, self.camera)

    def frame(self, session, i, tracked, detected=None, age=.05):
        # Substitute optical flow only. Solve PnP and apply the real session gates.
        now = i * .1
        image = np.zeros((48, 64, 3), np.uint8)
        recovery = None
        flows = [tracked] if session.uv is not None else []
        if detected is not None:
            flows.append(detected)
            recovery = dict(points=detected, gray=image[:, :, 0], epoch=session.epoch,
                            submitted_at=now-age, result=pnp.solve_pose(detected, self.camera, self.cfg))
        with patch.object(core, 'track', side_effect=flows):
            session.advance(image, now, i, i * 100., recovery)
        return session.payload(now)

    def test_jump_needs_independent_recheck_and_three_new_frames(self):
        s = core.PoseSession(self.camera, self.cfg, self.settings, test_recheck=True)
        start, jump, fresh = map(self.features, (0, 2.6, .4))
        for i in range(3):
            out = self.frame(s, i, start, start if i == 0 else None)
        self.assertTrue(out['pose_valid'])
        for i in range(3, 6):
            self.assertEqual(self.frame(s, i, jump)['reason'], 'pose_jump_rejected')
        self.assertFalse(self.frame(s, 6, jump, fresh, age=.5)['pose_valid'])
        self.assertFalse(self.frame(s, 7, jump, jump)['pose_valid'])
        self.assertEqual(s.reanchors, 0)
        self.assertFalse(self.frame(s, 8, jump, fresh)['pose_valid'])
        self.assertEqual(s.reanchors, 1)
        self.assertFalse(self.frame(s, 9, fresh)['pose_valid'])
        self.assertTrue(self.frame(s, 10, fresh)['pose_valid'])

    def test_initial_recheck_does_not_authorize_out_of_range_pose(self):
        for depth in (.126, .153):
            s = core.PoseSession(self.camera, self.cfg, self.settings, test_recheck=True)
            uv = self.features(0, depth)
            for i in range(3):
                out = self.frame(s, i, uv, uv if i == 0 else None)
                self.assertFalse(out['pose_valid'])
            self.assertTrue(live.recheck_due(s, False, 1., 0., .2))
            self.assertFalse(live.recheck_due(s, False, 1., 0., .8))
            self.assertFalse(live.recheck_due(s, True, 1., 0., .2))


if __name__ == '__main__':
    unittest.main(verbosity=2)
