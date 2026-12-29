"""Phase-2 planning with simulated paired publications and GetPose latency."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import stable_pose_selection as poses
from test_camera_handoff import transform
from view_scan import lock_source


class FreshHandoff(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'pose.json'
        self.feed = self.path.with_name('view_observation.json')
        self.report = self.path.with_name('selection.json')
        self.scan = dict(invocation='a'*32, camera_pid=123, lock_phase=2, lock_at=100.,
                         lock_by_frames=True, lock_samples=[
                             dict(at=100.-.1*i, matrix=transform()) for i in range(6,-1,-1)])

    def publish(self, at, mm=0., **changes):
        n = len(self.rows)+1
        row = dict(at=100.+at, pair_at=100.+at, acquisition_time=1100.+at, phase=2,
                   number=[n,n], clear=True, coverage=True, processed=True, scan=True,
                   pending=False, fitness=.95, rmse_m=.001, depth_gap=mm is None,
                   full=transform(mm) if mm is not None else None)
        row.update(changes)
        self.rows.append(row)
        poses.atomic_json(self.path, dict(scan_source=lock_source(self.scan), pose_valid=mm is not None,
            pose_fresh=mm is not None, quality_level='full_geometry', planning_ready=False,
            planning_block_reason='geometry', frame_acquisition_time=row['acquisition_time'],
            measurement_time=row['acquisition_time'], T_camera_from_socket_raw=row['full']))
        poses.atomic_json(self.feed, dict(invocation=self.scan['invocation'],pid=123,frames=self.rows))

    def collect(self, check, frames=((.1,0.),), lag=.03):
        self.clock, self.rows = 100.01, []
        self.publish(0.)
        queue = iter(frames)
        def advance(_):
            frame = next(queue, None)
            if frame is None:
                self.clock += 13.  # No more evidence before the original deadline.
                return
            self.clock = 100.+frame[0]+lag
            self.publish(*frame)
        self.confirm = Mock(side_effect=check)
        with patch.object(poses.time,'time',lambda:self.clock+1000.), \
             patch.object(poses.time,'monotonic',lambda:self.clock), \
             patch.object(poses.time,'sleep',advance):
            return poses.collect(None,'camera',self.report,
                handoff=poses.CameraHandoff(self.scan,self.path),confirm_stationary=self.confirm)

    def test_changed_target_while_waiting_for_pose(self):
        def changed():
            self.publish(.2,6.)
            self.clock = 100.23
        with self.assertRaises(RuntimeError):
            self.collect(changed)
        self.confirm.assert_called_once()
        self.assertEqual(json.loads(self.report.read_text())['status'],'refused')

    def test_new_result_must_agree_with_live_group_too(self):
        # The -2 mm reference rolls out of the one-second window during
        # GetPose. Both it and +2 mm fit the lock, but conflict with each other.
        def changed():
            self.publish(2.15,2.)
            self.clock = 102.18
        frames = ((.30,None),(.60,None),(.90,None),(1.05,-2.),
                  (1.35,None),(1.65,None),(1.95,0.))
        with self.assertRaises(RuntimeError):
            self.collect(changed,frames)
        self.confirm.assert_called_once()

    def test_fresh_update_does_not_repeat_getpose(self):
        def refreshed():
            self.publish(.2,.4)
            self.clock = 100.23
        chosen,stats = self.collect(refreshed)
        self.confirm.assert_called_once()
        self.assertEqual(stats['latest_measurement_time'],1100.2)
        self.assertEqual(chosen['stamp'],1100.2)
        self.assertEqual(chosen['matrix'],transform(.4))

    def test_pose_published_before_ring_is_not_a_matched_pair(self):
        def shifted():
            d = json.loads(self.path.read_text())
            d.update(frame_acquisition_time=1100.2,measurement_time=1100.2)
            poses.atomic_json(self.path,d)
            self.clock = 100.23
        with self.assertRaises(RuntimeError):
            self.collect(shifted)

    def test_burst_does_not_hide_a_conflict_beyond_seven_newest(self):
        def burst(first):
            self.publish(.14,first)
            for i in range(2,10):
                self.publish(.1+i*.04,.2)
            self.clock = 100.49
        with self.assertRaises(RuntimeError):
            self.collect(lambda:burst(6.))
        chosen,stats = self.collect(lambda:burst(.1))
        self.confirm.assert_called_once()
        self.assertGreater(chosen['stamp'],1100.1)
        self.assertEqual(stats['latest_measurement_time'],1100.46)

    def test_stale_unchanged_camera_and_failed_coverage(self):
        def stale():
            self.clock = 100.501
        def veto():
            self.publish(.2,coverage=False)
            self.clock = 100.23
        def expired():
            for at in (.4,.7,1.):
                self.publish(at)
            self.clock = 101.19
        for check in (stale,veto,expired):
            with self.subTest(check=check), self.assertRaises(RuntimeError):
                self.collect(check)

    def test_delayed_pair_keeps_reference_but_never_targets_it(self):
        # The first new measurement is already 1.05 s old at delivery of its
        # neighbour. A frame 0.9 s later still proves the same continuous pair.
        frames = ((.3,None),(.6,None),(.9,.1))
        chosen,stats = self.collect(lambda:None,frames,lag=.15)
        self.assertEqual((stats['inlier_samples'],stats['depth_gaps']),(2,2))
        self.assertEqual(chosen['stamp'],1100.9)
        self.assertEqual(chosen['payload']['measurement_time'],1100.9)
        self.confirm.assert_called_once()

    def test_expired_measurement_after_planner_start_is_only_evidence(self):
        frames = ((.15,None),(.3,None),(.45,None),(.6,None),(.75,None),(.9,None),
                  (1.05,0.),(1.35,None),(1.65,None),(1.95,.5))
        chosen,stats = self.collect(lambda:None,frames,lag=.15)
        self.assertEqual(stats['handoff_samples'],0)
        self.assertEqual(chosen['stamp'],1101.95)

    def test_long_camera_or_measurement_gap_and_conflicting_reference_refused(self):
        for frames in (((.45,None),(.70,None),(.90,.1)),
                       ((.35,None),(.70,None),(1.01,.1)),
                       ((.30,None),(.60,None),(.90,6.))):
            with self.subTest(frames=frames), self.assertRaises(RuntimeError):
                self.collect(lambda:None,frames,lag=.15)
            self.confirm.assert_not_called()
