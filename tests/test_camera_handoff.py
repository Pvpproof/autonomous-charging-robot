"""Stationary ICP handoff. Simulated camera packets and clocks only."""
from collections import deque
import copy
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'patches/jetson/nova2_tools'))
from patches.jetson.charging_socket_vision.test_vision_1217.view_signal import ViewFeed
from patches.jetson.charging_socket_vision.test_vision_1217 import scan_hint, mouth_region
import stable_pose_selection as poses
import view_scan


def transform(mm=0., degrees=0.):
    t = np.eye(4)
    t[:3,3] = [mm/1000, 0., .29]
    t[:3,:3] = Rotation.from_euler('z', degrees, degrees=True).as_matrix()
    return t.tolist()


class HandoffTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.path = self.root/'latest_pose_readonly.json'
        self.feed = self.root/'view_observation.json'
        self.report = self.root/'statistics.json'
        # Six seconds elapsed during planner startup. The initial poses are only a reference.
        self.scan = dict(invocation='a'*32, lock_phase=0, lock_at=94., camera_pid=789,
                         lock_samples=[dict(at=94.-.125*i, matrix=transform()) for i in range(6,-1,-1)])
        self.clock = 100.01
        for ctx in (patch.dict(os.environ, CHARGE_TEST_ICP='1', CHARGE_SCAN_TEST='1'),
                    patch.object(poses.time, 'monotonic', side_effect=lambda:self.clock),
                    patch.object(poses.time, 'time', side_effect=lambda:self.clock+1000.)):
            self.addCleanup(ctx.stop)
            ctx.start()
        self.rows = [dict(at=100.-.125*i, pair_at=100.-.125*i, acquisition_time=1100.-.125*i,
                          number=[20-i,20-i], phase=0, processed=True, pending=False, scan=True,
                          coverage=True, clear=True, full=transform((3-i)*.2), fitness=.9-i*.01, rmse_m=.002)
                     for i in range(6,-1,-1)]

    def publish(self, **changes):
        row = self.rows[-1]
        packet = dict(invocation=self.scan['invocation'], pid=789, frames=self.rows)
        pose = dict(scan_source=view_scan.lock_source(self.scan), pose_valid=True, pose_fresh=True,
                    quality_level='full_geometry', planning_ready=False, planning_block_reason='geometry',
                    frame_acquisition_time=row['acquisition_time'], measurement_time=row['acquisition_time'],
                    T_camera_from_socket_raw=row['full'], fitness=row['fitness'], rmse_m=row['rmse_m'])
        pose.update(changes)
        poses.atomic_json(self.path, pose)
        poses.atomic_json(self.feed, packet)

    def handoff(self):
        return poses.CameraHandoff(self.scan, self.path)

    def observation(self, missing=(4,5), step=.08, count=9):
        self.rows = []
        for i in range(count):
            at = 100. - (count-1-i)*step
            self.rows.append(dict(at=at, pair_at=at, acquisition_time=at+1000.,
                                  number=[40+i,40+i], phase=2, processed=True, scan=True,
                                  coverage=True, clear=True, pending=False, fitness=.93, rmse_m=.001,
                                  full=None if i in missing else transform(i*.1), depth_gap=i in missing))
        gate = view_scan.ScanGate('unused', self.scan['invocation'])
        gate.phase = 2
        gate.results.extend(self.rows)
        return gate

    def test_seven_real_poses_across_depth_loss_go_to_planning(self):
        gate = self.observation()
        self.assertIsNone(gate.locked(90.))
        accepted = gate.locked(90., by_frames=True)
        group, stats = accepted['group'], accepted['stats']
        self.assertEqual([r['number'][0] for r in group], [40,41,42,43,46,47,48])
        self.assertLess(stats['span_s'], .7)
        self.assertEqual((stats['inlier_samples'],stats['depth_gaps']), (7,2))
        self.scan.update(lock_phase=2,lock_at=100.,lock_by_frames=True,
                         lock_samples=[dict(at=r['at'],matrix=r['full']) for r in group])
        self.publish()
        bridge = self.handoff()
        with self.assertRaises(ValueError):  # A lock alone cannot satisfy planning.
            bridge.read()
        def next_frame(_):
            self.assertLess(self.clock,100.08)
            self.clock = 100.1
            self.rows.append(dict(self.rows[-1], at=100.08, pair_at=100.08, number=[49,49],
                                  acquisition_time=1100.08,full=transform(.9)))
            self.publish()
        with patch.object(poses.time,'sleep',side_effect=next_frame):
            chosen, stats = poses.collect(None, 'camera', self.report, handoff=bridge)
        self.assertEqual(stats['latest_measurement_time'],1100.08)
        self.assertEqual(stats['lock_reference_samples'],7)
        self.assertEqual(stats['handoff_samples'],1)
        self.assertEqual(stats['depth_gaps'],0)
        self.assertEqual(chosen['stamp'],1100.08)
        self.assertIn(chosen['matrix'],[r['full'] for r in self.rows])
        self.assertEqual(chosen['stamp'],chosen['payload']['measurement_time'])

    def test_slow_stationary_check_requires_a_new_observation(self):
        gate = self.observation()
        group = gate.locked(90., by_frames=True)['group']
        self.scan.update(lock_phase=2, lock_at=100., lock_by_frames=True,
                         lock_samples=[dict(at=r['at'], matrix=r['full']) for r in group])
        bridge = self.handoff()
        self.publish()
        checks = []
        def stationary():
            checks.append(self.clock)
            if len(checks) == 1:
                self.clock += 1.1
        def advance(_):
            self.assertLess(len(checks), 2)
            self.assertLess(self.clock, 102.)
            self.clock += .08
            at = self.clock-.01
            n = self.rows[-1]['number'][0]+1
            self.rows.append(dict(self.rows[-1], at=at, pair_at=at, number=[n,n],
                                  acquisition_time=at+1000., full=transform(.8)))
            self.publish()
        with patch.object(poses.time, 'sleep', side_effect=advance):
            chosen, stats = poses.collect(None, 'camera', self.report, handoff=bridge,
                                          confirm_stationary=stationary)
        self.assertEqual(len(checks), 2)
        self.assertGreater(chosen['stamp'], 1000.+checks[0]+1.1)
        self.assertEqual(stats['handoff_samples'], 0)

    def test_only_identified_depth_gaps_in_a_continuous_stream(self):
        for missing in ((1,3,5,7,9,11), (3,4), (1,4), (4,5,6), tuple(range(2,10))):
            gate = self.observation(missing,step=.065,count=len(missing)+7)
            self.assertIsNotNone(gate.locked(90.,by_frames=True))
        for missing,step,count in [(tuple(range(1,11)),.1,17),((5,8),.08,9),
                                   ((1,3,5,7,9,11),.26,13), ((),.41,7),((3,4),.08,8)]:
            with self.subTest(missing=missing,step=step):
                gate = self.observation(missing,step,count)
                self.assertIsNone(gate.locked(90.,by_frames=True))
        for i,change in [(4,dict(depth_gap=False)),(4,dict(pending=True)),(4,dict(clear=False)),
                         (5,dict(coverage=False)),(4,dict(scan=False)),(4,dict(phase=1)),
                         (4,dict(number=[43,44])),(4,dict(acquisition_time=1100.)),
                         (3,dict(full=transform(3.5))),(2,dict(full=transform(0.,3.1))),
                         (8,dict(full=transform(5.))),(6,dict(pair_at=99.))]:
            with self.subTest(change=change):
                gate = self.observation()
                self.rows[i].update(change)
                self.assertIsNone(gate.locked(90.,by_frames=True))
        gate = self.observation()
        self.assertIsNone(gate.locked(self.rows[0]['at'],by_frames=True))
        self.clock += .401
        self.assertIsNone(gate.locked(90.,by_frames=True))

    def test_sparse_lock_and_planner_after_depth_dropout(self):
        # Two short bursts separated by eight missing pairs. All pixels used
        # for the target must come from the resumed stream, not this group.
        gate = self.observation(missing=tuple(range(3,11)), step=.085, count=15)
        accepted = gate.locked(90., by_frames=True)
        self.assertEqual(accepted['stats']['depth_gaps'],8)
        self.assertGreater(accepted['stats']['span_s'],1.)
        self.scan.update(lock_phase=2, lock_at=100., lock_by_frames=True,
                         lock_samples=[dict(at=r['at'], matrix=r['full']) for r in accepted['group']])
        self.clock = 102.
        bridge = self.handoff()
        self.rows = [dict(self.rows[-1], at=101.94, pair_at=101.94, acquisition_time=1101.94,
                          full=transform(.3), number=[80,80])]
        self.publish()
        def new_sample(_):
            self.assertEqual(len(self.rows),1)
            self.clock = 102.17
            self.rows.append(dict(self.rows[-1], at=102.15, pair_at=102.15, acquisition_time=1102.15,
                                  full=transform(.4),number=[81,81]))
            self.publish()
        with patch.object(poses.time,'sleep',side_effect=new_sample):
            chosen,stats = poses.collect(None,'camera',self.report,handoff=bridge)
        self.assertEqual((stats['lock_reference_samples'],stats['inlier_samples']),(7,2))
        self.assertEqual(chosen['stamp'],1102.15)
        self.assertEqual(chosen['matrix'],self.rows[-1]['full'])

    def test_gap_classification_is_limited_to_identifiable_missing_depth(self):
        invalid='invalid: no_contour_or_insufficient_raw_depth'
        for reason,projected,status,allowed in [
                ('missing_plate_plane','missing_depth_region',invalid,True),
                ('insufficient_mouth_depth','insufficient_mouth_depth',invalid,True),
                ('selected',None,'invalid: icp_reprojection_insufficient_mouth_depth',True),
                ('missing_plate_plane','missing_or_ambiguous_depth_region',invalid,False),
                ('missing_plate_plane','ambiguous_depth_regions',invalid,False),
                ('ambiguous_visual_regions','missing_depth_region',invalid,False),
                ('insufficient_mouth_depth','solid_core',invalid,False),
                ('selected',None,'candidate: no_accepted_candidates',False),
                ('selected',None,'candidate: pending_confirmation',False)]:
            with self.subTest(status=status,projected=projected):
                feed=ViewFeed.__new__(ViewFeed)
                row=dict(at=1., processed=False)
                feed.scan,feed.panel_test,feed.phase=True,True,2
                feed.pair_at,feed.recent=1.,deque([row])
                diag=dict(status=status,segmentation_reason=reason,profile_trace=dict(projected_reason=projected))
                with patch.object(feed,'_publish'):
                    feed.write(None,None,None,diag,1.,None,None,False)
                self.assertIsNone(row['full'])
                self.assertIs(row['depth_gap'],allowed)

    def test_lost_or_changed_target_cannot_reuse_prior_observation(self):
        gate = self.observation()
        group = gate.locked(90.,by_frames=True)['group']
        self.scan.update(lock_phase=2,lock_at=100.,lock_by_frames=True,
                         lock_samples=[dict(at=r['at'],matrix=r['full']) for r in group])
        self.publish()
        self.clock += 1.
        for change in (dict(clear=False),dict(coverage=False),dict(depth_gap=False),dict(pending=True)):
            gate=self.observation()
            self.rows = self.rows[-3:]
            for r in self.rows:
                for k in ('at','pair_at','acquisition_time'):
                    r[k] += 1.
            self.rows[1].update(full=None, depth_gap=True)
            self.rows[1].update(change)
            self.publish()
            with self.assertRaises(ValueError):
                self.handoff().read()
        for r in self.observation().results:
            for k in ('at','pair_at','acquisition_time'):
                r[k] += 1.
            if r['full'] is not None:
                r['full']=transform(6.)
        self.publish()
        bridge = self.handoff()
        samples=bridge.read()
        with self.assertRaisesRegex(RuntimeError,'锁定时'):
            poses.select(samples,poses.LIVE_CHECK,reference=bridge.reference,fresh_after=1100.)
        # The new pair agrees with the medoid but exceeds the original group's
        # outermost pose. Matching only the chosen representative is insufficient.
        for s in samples:
            s['matrix'] = transform(3.2)
        self.assertTrue(poses.matches_camera_lock(bridge.anchor,samples[-1]['matrix']))
        with self.assertRaises(ValueError):
            poses.select(samples,poses.LIVE_CHECK,reference=bridge.reference,fresh_after=1100.)

    def test_real_medoid_and_one_post_start_frame(self):
        self.publish()
        bridge = self.handoff()
        def next_frame(_):
            self.assertLess(self.clock, 100.1)
            self.clock += .125
            self.rows.append(dict(self.rows[-1], at=100.125, pair_at=100.125, acquisition_time=1100.125,
                                  number=[21,21], full=transform(.8)))
            self.publish()
        with patch.object(poses.time,'sleep',side_effect=next_frame) as sleep:
            chosen, stats = poses.collect(None,'camera',self.report,handoff=bridge)
        self.assertEqual(sleep.call_count, 1)
        self.assertEqual(stats['handoff_samples'], 7)
        self.assertEqual(stats['latest_measurement_time'], 1100.125)
        actual = next(r for r in self.rows if r['acquisition_time']==chosen['stamp'])
        self.assertEqual(chosen['matrix'], actual['full'])
        self.assertEqual(chosen['payload']['measurement_time'], chosen['stamp'])
        self.assertEqual(chosen['payload']['fitness'], actual['fitness'])
        self.assertFalse(chosen['payload']['planning_ready'])
        self.assertGreater(chosen['stamp'], self.scan['lock_at']+1000.)

    def test_distinct_frames_only_and_file_publish_race(self):
        self.publish()
        bridge = self.handoff()
        with patch.object(view_scan, 'check_home_jitter') as detect:
            self.assertEqual(len(bridge.read()), 7)
            self.assertIsNone(bridge.read())
            self.publish()
            self.assertIsNone(bridge.read())
            detect.assert_called_once()
        self.publish(frame_acquisition_time=1100.1)
        self.assertIsNone(self.handoff().read())

    def test_no_bridging_holes_or_repeated_data(self):
        initial = copy.deepcopy(self.rows)
        for change in (dict(pending=True), dict(clear=False), dict(coverage=False), dict(full=None),
                       dict(phase=1), dict(at=99.,pair_at=99.), dict(acquisition_time=1100.),
                       dict(number=[20,19]), dict(processed=False,pair_at=99.75)):
            with self.subTest(change=change):
                self.rows = copy.deepcopy(initial)
                self.rows[-2].update(change)
                self.publish()
                samples = self.handoff().read()
                self.assertLess(samples[-1]['stamp']-samples[0]['stamp'],.7)

    def test_mismatched_source_or_stale_or_insufficient_depth(self):
        self.publish(scan_source=dict(view_scan.lock_source(self.scan),pid=2))
        with self.assertRaises(RuntimeError):
            self.handoff().read()
        self.publish()
        self.clock += .41
        with self.assertRaises(ValueError):
            self.handoff().read()
        self.clock -= .41
        self.rows[-1]['coverage'] = False
        self.publish()
        with self.assertRaises(ValueError):
            self.handoff().read()
        self.rows[-1]['phase'] = 2
        self.publish()
        with self.assertRaises(RuntimeError):
            self.handoff().read()

    def test_stable_but_different_target_stops(self):
        for t in (transform(3.1),transform(0.,3.1)):
            for r in self.rows:
                r['full'] = t
            self.publish()
            bridge = self.handoff()
            samples = bridge.read()
            policy = dict(poses.POLICIES['camera'],min_span_s=.7)
            chosen,_ = poses.select(samples,policy)
            with self.assertRaisesRegex(RuntimeError,'锁定时'):
                bridge.verify(chosen,samples[-1],policy)

    def test_one_angular_spike_waits_for_a_new_frame_only_within_deadline(self):
        # A 3.03-degree tail can be close to the live medoid but outside the original lock.
        for r in self.rows:
            r['full'] = transform(degrees=.6)
        self.rows[-1]['full'] = transform(degrees=3.03)
        self.publish()
        self.clock = 100.
        bridge = self.handoff()
        def recover(_):
            self.assertFalse(self.report.exists())
            self.assertLess(self.clock,100.1)
            self.clock += .125
            self.rows.append(dict(self.rows[-1],at=self.clock,pair_at=self.clock,number=[21,21],
                                  acquisition_time=1100.125, full=transform(degrees=.6)))
            self.publish()
        with patch.object(poses.time,'sleep',side_effect=recover):
            chosen,stats = poses.collect(None,'camera',self.report,handoff=bridge)
        self.assertEqual(stats['latest_measurement_time'],1100.125)
        self.assertEqual(chosen['matrix'],transform(degrees=.6))
        self.report.unlink()
        self.clock = 100.
        self.rows.pop()
        self.publish()
        with patch.object(poses.time,'sleep',side_effect=lambda dt:setattr(self,'clock',self.clock+dt)):
            with self.assertRaisesRegex(RuntimeError,'latest_measurement_disagrees_with_lock'):
                poses.collect(None,'camera',self.report,handoff=self.handoff())
        self.assertLessEqual(self.clock,112.031)
        self.assertEqual(json.loads(self.report.read_text())['status'],'refused')

    def test_expired_prehistory_and_invalid_frame_leave_window_immediately(self):
        self.clock = 100.26
        self.publish()
        bridge = self.handoff()
        samples = bridge.read()
        self.assertEqual(len(samples),6)
        self.assertTrue(all(0 <= self.clock+1000.-s['stamp'] <= 1. for s in samples))
        with self.assertRaisesRegex(ValueError,'span_too_short'):
            poses.select(samples,dict(poses.POLICIES['camera'],min_span_s=.7))
        self.rows[-1]['full'] = None
        for i in range(7):
            t = self.clock+.125*i
            self.rows.append(dict(self.rows[-1],at=t,pair_at=t,number=[21+i,21+i],
                                  acquisition_time=t+1000.,full=transform()))
        self.clock = t
        self.publish()
        samples = bridge.read()
        self.assertEqual(len(samples),7)
        self.assertEqual(samples[0]['stamp'],1100.26)
        chosen,_ = poses.select(samples,dict(poses.POLICIES['camera'],min_span_s=.7))
        bridge.verify(chosen,samples[-1],poses.POLICIES['camera'])

    def test_jitter_on_invalid_latest_frame_is_returned_only_at_home(self):
        for r in self.rows[1::2] + [self.rows[-1]]:
            r['full'] = None
        self.publish(pose_valid=False,pose_fresh=False)
        with self.assertRaises(view_scan.UnstableHome):
            self.handoff().read()
        self.scan['lock_phase'] = 2
        for r in self.rows:
            r['phase'] = 2
        self.publish(pose_valid=False,pose_fresh=False)
        with self.assertRaises(ValueError):
            self.handoff().read()

    def test_camera_adds_only_three_scalars_to_existing_row(self):
        feed = ViewFeed.__new__(ViewFeed)
        row = dict(at=100.,processed=False)
        feed.scan,feed.phase,feed.pair_at,feed.recent = True,2,100.,deque([row])
        self.publish()
        pose = json.loads(self.path.read_text())
        diag = dict(acquisition_time=1100.,display_T=pose['T_camera_from_socket_raw'])
        with patch.object(feed,'_publish'):
            feed.write(None,None,None,diag,100.,None,None,True,pose)
        self.assertEqual(row['full'],pose['T_camera_from_socket_raw'])
        self.assertEqual(row['acquisition_time'],1100.)
        self.assertEqual(row['fitness'],pose['fitness'])
        self.assertFalse(any(isinstance(v,dict) for v in row.values()))

    def test_delayed_pose_does_not_break_the_camera_or_count_as_a_hit(self):
        feed = ViewFeed.__new__(ViewFeed)
        row = dict(at=100.,processed=False)
        feed.scan,feed.phase,feed.pair_at,feed.recent = True,2,100.,deque([row])
        self.publish(pose_fresh=False)
        with patch.object(feed,'_publish') as publish:
            feed.write(None,None,None,dict(acquisition_time=1100.,display_T=transform()),100.,
                       None,None,True,json.loads(self.path.read_text()))
        publish.assert_called_once()
        self.assertTrue(row['processed'])
        self.assertIsNone(row['full'])
        self.assertNotIn('fitness',row)

    def test_contact_fallback_does_not_run_on_success_ambiguity_or_other_modes(self):
        for linked,phase,reason,mouth,expected in [
                (True,0,'missing_signed_d_profile',None,1), (True,0,'selected',[338,245],0),
                (True,0,'ambiguous_depth_regions',None,0), (True,0,'ambiguous_visual_regions',None,0),
                (False,0,'missing_plate_plane',None,0), (True,2,'missing_plate_plane',None,0)]:
            feed=ViewFeed.__new__(ViewFeed)
            row=dict(at=1.,processed=False,clear=True,coverage=True,dark_regions=1)
            feed.scan,feed.panel_test,feed.phase=True,linked,phase
            feed.pair_at,feed.recent=1.,deque([row])
            with patch.object(feed,'_publish'),patch.object(scan_hint,'mouth_hint',return_value=mouth), \
                    patch.object(scan_hint,'contact_hint',return_value=dict(center=[310,240])) as find:
                feed.write(None,None,None,dict(segmentation_reason=reason),1.,None,None,False)
                self.assertEqual(find.call_count,expected)
                self.assertEqual('contacts' in row,bool(expected))
                self.assertIsNone(row['full'])

    def test_flat_or_missing_depth_cannot_confirm_a_contact_layout(self):
        k=dict(fx=600.,fy=600.,scale=.001)
        for value in (0,300):
            depth=np.full((480,640),value,np.uint16)
            self.assertIsNone(scan_hint._housing_depth(depth,k,320,240,148))
        depth[166:314,246:394]=235
        self.assertEqual(scan_hint._housing_depth(depth,k,320,240,148),235.)

    def test_extended_mouth_requires_a_recess_in_both_parts_of_the_same_frame(self):
        import cv2
        k = dict(fx=600., fy=600., cx=320., cy=240.)
        def project(points):
            return np.asarray(points)*2 + [320,240]
        def index(points):
            x,y = np.rint(project(points)).astype(int).T
            return y,x
        quad = project([[-37,-37],[37,-37],[37,37],[-37,37]])
        color = np.full((480,640,3), 120, np.uint8)
        cv2.fillConvexPoly(color, np.rint(project(mouth_region.CURVE)).astype(np.int32), (10,10,10))
        # Match the measured sparse frame: 24 of 225 center returns,
        # plus 36 returns in the additional interior.
        center = index(mouth_region._CORE[::9][:24])
        outer = index(mouth_region._INNER[~mouth_region._CENTER][::3][:36])
        def check(c, o, lip=285, stopped=True):
            d = np.zeros((480,640),np.uint16)
            d[index(mouth_region.LIP)], d[center], d[outer] = lip, c, o
            return mouth_region.verify(color, d, dict(k,observation_stop=stopped), .001, quad,
                                       project=project, normal=np.array([0.,0.,-1.]))
        self.assertFalse(check(289,289,stopped=False)[0])
        ok, profile = check(289,289)
        self.assertTrue(ok,profile)
        self.assertLess(profile['core_valid'],.15)
        self.assertGreater(profile['inner_valid'],.15)
        for c,o,lip in ((0,289,285),(285,289,285),(289,285,285),(289,289,0),(286,286,285)):
            self.assertFalse(check(c,o,lip)[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
