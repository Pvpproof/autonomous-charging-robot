"""Run the V3 freeze entry on two temporary JSON streams, with no live reference."""
import contextlib
import io
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import stable_pose_selection as poses


class StartStream(unittest.TestCase):
    def run_stream(self, age, *, invalid=False, mixed=False, panel=True):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        entry = Path(__file__).resolve().parents[1]/'patches/jetson/nova2_tools/freeze_pnp_v3_target.py'
        live = '/home/nvidia/charging_socket_vision/results/realtime_runs'
        source = entry.read_text()
        self.assertEqual(source.count(live), 1)
        code = compile(source.replace(repr(live), repr(str(root))), str(entry), 'exec')
        self.assertNotIn('/home/nvidia/', source.replace(repr(live), repr(str(root))))
        self.now = 100.
        def publish(stream, stamp, bad):
            record = dict(request_id='req-'+stream, plan_id='plan-'+stream, measurement_time=stamp)
            target = dict(record, pose_source='rgb_pnp_v3', pose_valid=True,
                          T_base_from_socket=[] if bad else np.eye(4).tolist())
            request = dict(record, source='rgb_pnp_v3', status='complete')
            if mixed:
                request['plan_id'] = 'other'
            (root/'latest_camera_socket_target.json').write_text(json.dumps(target))
            (root/'latest_camera_plan_request.json').write_text(json.dumps(request))
        publish('old', self.now-age, invalid)
        def publish_next(_):
            self.now += .08 if not mixed else 5.
            publish('current', self.now, False)
        clock = SimpleNamespace(time=lambda:self.now, monotonic=lambda:self.now, sleep=publish_next)
        ref = SimpleNamespace(executed_camera_reference=lambda p:dict(cycle_id='cycle'))
        stderr = io.StringIO()
        with patch.dict(sys.modules, camera_reference=ref, time=clock), patch.object(poses,'time',clock), \
             patch.dict(os.environ, CHARGE_SCAN_TEST='1' if panel else '0'), \
             contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(stderr):
            try:
                exec(code, {})
            except SystemExit as exc:
                self.assertEqual(exc.code, 2)
                self.assertFalse(any(root.glob('frozen_*.json')))
                return stderr.getvalue()
        target = json.loads((root/'frozen_pnp_v3_socket_target.json').read_text())
        request = json.loads((root/'frozen_pnp_v3_request.json').read_text())
        self.assertEqual(target['request_id'], request['request_id'])
        self.assertEqual(target['live_request_id'], 'req-current')
        self.assertEqual(request['live_plan_id'], 'plan-current')
        self.assertGreaterEqual(target['pose_selection']['inlier_samples'], 15)
        self.assertGreaterEqual(target['pose_selection']['inlier_span_s'], 1.)
        self.assertEqual(target['cycle_id'], 'cycle')
        return ''

    def test_prior_pair_does_not_pin_a_new_collection(self):
        for age in (5., .03):
            with self.subTest(age=age):
                self.assertEqual(self.run_stream(age), '')

    def test_invalid_transform_cannot_pin_the_stream(self):
        self.assertEqual(self.run_stream(0.,invalid=True), '')

    def test_after_valid_measurement_restart_is_fatal(self):
        self.assertIn('桥接重启', self.run_stream(0.))

    def test_mixed_pair_never_freezes(self):
        self.assertIn('测量记录不匹配', self.run_stream(5.,mixed=True))

    def test_outside_panel_behavior_unchanged(self):
        self.assertIn('桥接重启', self.run_stream(.03,panel=False))
