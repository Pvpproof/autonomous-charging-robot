"""Home ICP handoff while GetPose is pending. No ROS or hardware."""
import unittest
from unittest.mock import Mock, patch

import test_camera_handoff as camera
import stable_pose_selection as poses


class HomeRefresh(unittest.TestCase):
    def setUp(self):
        self.cam = camera.HandoffTests()
        self.cam.setUp()
        self.addCleanup(self.cam.doCleanups)
        for row in self.cam.rows:
            row['full'] = camera.transform()
        self.cam.publish()

    def frame(self, mm):
        last = self.cam.rows[-1]
        at, n = last['at'] + .125, last['number'][0] + 1
        self.cam.clock = at + .01
        self.cam.rows.append(dict(last, at=at, pair_at=at, acquisition_time=at+1000.,
                                  number=[n, n], full=camera.transform(mm)))
        self.cam.publish()

    def collect(self, during_query):
        # Only one new frame before GetPose. A retry has no additional evidence.
        def advance(_):
            if self.cam.clock < 100.125:
                self.frame(0.)
            else:
                self.cam.clock += 13.

        self.query = Mock(side_effect=during_query)
        with patch.object(poses.time, 'sleep', advance):
            return poses.collect(None, 'camera', self.cam.report, handoff=self.cam.handoff(),
                                 confirm_stationary=self.query)

    def test_quick_query_keeps_the_new_frame(self):
        chosen, _ = self.collect(lambda: None)
        self.query.assert_called_once()
        self.assertEqual(chosen['stamp'], 1100.125)

    def test_fresh_consistent_frames_refresh_the_target(self):
        def refresh():
            for _ in range(6):
                self.frame(.4)

        chosen, stats = self.collect(refresh)
        self.query.assert_called_once()
        self.assertEqual(stats['latest_measurement_time'], 1100.875)
        self.assertGreater(chosen['stamp'], 1100.125)
        self.assertEqual(chosen['matrix'], camera.transform(.4))
        self.assertEqual(chosen['payload']['measurement_time'], chosen['stamp'])

    def test_six_mm_shift_during_getpose_rejected(self):
        def shift():
            for _ in range(6):
                self.frame(6.)

        with self.assertRaises(RuntimeError):
            self.collect(shift)
        self.query.assert_called_once()

    def test_stalled_camera_cannot_confirm_home(self):
        def stall():
            self.cam.clock += .401

        with self.assertRaises(RuntimeError):
            self.collect(stall)
        self.query.assert_called_once()
