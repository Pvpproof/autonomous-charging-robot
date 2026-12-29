"""Synthetic parking checks, including the Dec 29 feedback timing. No ROS or devices."""
import json
from copy import deepcopy
from itertools import permutations
import math
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from charging_robot.arm import arm_approval, view_base
from charging_robot.navigation.station_parking import ParkingCheck, speed_limit
from charging_robot.shared.json_file import write_json
from charging_robot.returning.raw_odom_mode import RawTracker


class ParkingProofTests(unittest.TestCase):
    def setUp(self):
        clock = patch.object(view_base.time, 'monotonic', return_value=10.)
        self.now = clock.start()
        self.addCleanup(clock.stop)
        raw = dict(source_key='driver', raw_epoch='panel-session', velocity=[0., 0., 0.],
                   received_at=9.95, source_stamp=99.875)
        arbiter = dict(owner='panel', instance_id='arbiter', raw_epoch='arbiter-session',
                       raw_source_key='driver', mode='stop', fault=None, commissioned=True,
                       graph_ready=True, driver_gate_verified=True, driver_watchdog_ready=True,
                       driver_reset_pending=False, raw_odom_ready=True, output_monotonic_s=9.98,
                       output_v_m_s=0., output_w_rad_s=0.)
        self.state = dict(control_owner='panel', docking_hold=True, software_stop=False,
                          motion_recovery_required=False, busy=False, navigation_busy=False,
                          return_active=False, manual=False, manual_stop_pending=False,
                          stop_reset_pending=False, arbiter=arbiter, arbiter_age=.01,
                          stationary_since=7., stationary_s=3., stationary_samples=30,
                          velocity=[0., 0.], odom_age=.04, odom_frame_valid=True, ros_now=100.,
                          raw_stationary_since=7., raw_stationary_s=3., raw_stationary_samples=30,
                          raw_odom=raw, raw_odom_error=None, raw_odom_timing=dict(
                              checked_at=10., received_at=raw['received_at'], source_stamp=raw['source_stamp']))

    def test_source_age_includes_elapsed_time_since_snapshot(self):
        packet = view_base.evidence(self.state, 'trial')
        self.now.return_value = 10.125  # 125 ms at capture plus another 125 ms
        self.assertEqual(view_base.evidence(packet['snapshot'], 'trial'), packet)
        self.now.return_value = 10.126
        with self.assertRaisesRegex(view_base.ExpiredFeedback, '原始里程源 251.0 毫秒'):
            view_base.evidence(packet['snapshot'], 'trial')

    def test_panel_raw_failure_revokes_proof_and_preserves_last_timestamps(self):
        identity = view_base.evidence(self.state, 'trial')['identity']
        with tempfile.TemporaryDirectory() as directory:
            state_file = Path(directory) / 'arm-tool-trial.json'
            proof = view_base.ParkingProof(state_file, identity, lambda: self.state)
            proof._refresh()
            self.assertEqual(view_base.read_proof(proof.path, 'trial'), identity)
            self.state.update(raw_odom=None, raw_odom_error='原始里程反馈过期')
            self.state['raw_odom_timing'].update(received_at=9.74, source_stamp=99.72)
            with patch.object(proof.closed, 'wait', side_effect=[False, True]):
                proof._run()  # one synchronous refresh, no background thread
            self.assertFalse(proof.path.exists())
            with self.assertRaisesRegex(RuntimeError, '已撤销停车凭证.*面板原始里程.*接收 260.0，源 280.0'):
                view_base.read_proof(proof.path, 'trial')

    def test_arbiter_failure_is_distinct_from_missing_panel_feedback(self):
        self.state['arbiter'].update(raw_odom_ready=False, raw_odom_error='时间戳重复')
        with self.assertRaisesRegex(RuntimeError, '仲裁原始里程时间戳重复') as error:
            view_base.evidence(self.state, 'trial')
        self.assertNotIn('面板原始里程', str(error.exception))

    def test_simultaneous_invalid_frame_and_driver_state(self):
        self.state.update(odom_frame_valid=False, software_stop=True)
        self.state['arbiter'].update(driver_watchdog_ready=False)
        with self.assertRaises(RuntimeError) as error:
            view_base.evidence(self.state, 'trial')
        for reason in ('里程计坐标系或时间戳异常', '软件停车', '驱动看门狗未就绪'):
            self.assertIn(reason, str(error.exception))

    def delayed(self, stage):
        # Match the rounded ages from the failed gun preflight. Subsequent callbacks are synthetic.
        self.state.update(arbiter_age=.2315, odom_age=.1383, parking_continuous_since=8.)
        self.state['arbiter']['output_monotonic_s'] = 10.-.23706
        self.state['raw_odom'].update(received_at=10.-.0261, source_stamp=100.-.1383)
        self.state['raw_odom_timing'].update(received_at=10.-.0261, source_stamp=100.-.1383)
        identity = view_base.evidence(self.state, 'trial')['identity']
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        state = self.root/'arm-tool-trial.json'
        proof = view_base.ParkingProof(state, identity, lambda: self.state)
        self.ticket = state.with_suffix('.test-step')
        self.scan = state.with_suffix('.scan-once')
        self.report = self.root/'view-trial-trial.json'
        for ctx in (patch.object(arm_approval, 'RUNS', self.root),
                    patch.dict(os.environ, CHARGE_VIEW_INVOCATION='trial', CHARGE_VIEW_BASE=str(proof.path))):
            ctx.start()
            self.addCleanup(ctx.stop)
        write_json(state, dict(invocation='trial', phase='running', action='test', observe=True, scan_test=True))
        arm_approval.issue_test(state, identity, 9.)
        if stage == 'scan':
            write_json(self.scan, dict(identity=identity, approved_at=9., kind='single_observation_130_150'))
        else:
            write_json(self.report, dict(invocation='trial', outcome='locked', ready_for_test=True,
                                          base_identity=identity, lock_phase=2, cycle_id='cycle'))
            write_json(self.root/'workflow_cycle.json', dict(status='started', cycle_id='cycle'))
        if stage == 'gun':
            write_json(self.ticket, dict(kind='panel_test', identity=identity, approved_at=9.,
                                         stage='gun', previous='camera1', cycle_id='cycle'))
            write_json(self.root/'latest_camera_pose_selection.json', dict(
                stage='camera', status='accepted', camera_plan_id='camera1', cycle_id='cycle'))
            write_json(self.root/'latest_camera_execution_feedback.json', dict(
                stage='camera', status='verified', plan_id='camera1', passed=True))
        proof._refresh()
        self.now.return_value = 10.03406
        return proof

    def fresh_sample(self):
        now = self.now.return_value
        self.state = dict(self.state, arbiter_age=.01, odom_age=.02, ros_now=now+90,
                          arbiter=dict(self.state['arbiter'], output_monotonic_s=now-.02),
                          raw_odom=dict(self.state['raw_odom'], received_at=now-.01, source_stamp=now+90-.02),
                          raw_odom_timing=dict(checked_at=now, received_at=now-.01, source_stamp=now+90-.02))

    def witnessed(self, stage='camera'):
        # Measured panel timing. Witness and relay sequence are synthetic.
        proof=self.delayed(stage)
        self.now.return_value=10.
        self.state.update(odom_age=.1537,arbiter_age=.0306,odom_received_at=9.95,odom_source_stamp=99.8463)
        self.state['arbiter'].update(output_monotonic_s=9.9287,
            parking_witness=dict(since=8.,source_stamp=99.845,relay_sequence=51))
        self.state['raw_odom'].update(pose=[2.,1.,0.],relay_sequence=50,relay_still_from=1,relay_received_ros=99.8048,
                                      received_at=9.9211,source_stamp=99.7948)
        self.state['raw_odom_timing'].update(received_at=9.9211,source_stamp=99.7948)
        proof._refresh()
        self.now.return_value=10.3105
        self.state=dict(self.state,parking_continuous_since=None,raw_odom=None,
                        raw_odom_error='原始里程反馈过期',ros_now=100.3105,
                        raw_odom_timing=dict(proof.last['raw_odom_timing'],checked_at=10.3105),
                        odom_age=.4642,arbiter_age=.3411)
        return proof

    def arrive(self, proof, lane):
        now = self.now.return_value
        if lane=='raw':
            raw=dict(proof.last['raw_odom'],source_stamp=now+90-.05,received_at=now-.02,
                     relay_sequence=60,relay_received_ros=now+90-.04)
            self.state.update(raw_odom=raw,raw_odom_error=None,
                              raw_odom_timing=dict(checked_at=now,received_at=now-.02,source_stamp=raw['source_stamp']))
        if lane=='odom':
            self.state.update(odom_age=.05,odom_received_at=now-.02,odom_source_stamp=now+90-.05)
        if lane=='arbiter':
            w=dict(since=8.,source_stamp=now+90-.05,relay_sequence=60)
            self.state.update(arbiter_age=.01,arbiter=dict(self.state['arbiter'],
                              output_monotonic_s=now-.01,parking_witness=w))

    def test_queued_raw_is_historical_until_new_message_arrives(self):
        proof=self.witnessed()
        original=proof.path.read_bytes()
        tracker=RawTracker()
        tracker.bind(dict(publisher_gid='driver'))
        def emit(i,received,stamp):
            return tracker.update([2.,1.,0.],[0.,0.,0.],stamp,received,received+90.,
                                  'odom_combined','base_footprint','driver',parking=proof,
                                  relay=dict(relay_sequence=i,relay_received_ros=stamp+.01))
        emit(50,9.9211,99.7948)
        emit(51,10.23711,99.84625)
        with self.assertRaisesRegex(ValueError,'反馈过期'):
            tracker.current(10.3105,100.3105)
        self.assertIsNone(tracker.error)
        proof._refresh()
        self.assertEqual(proof.path.read_bytes(),original)
        with self.assertRaises(view_base.ExpiredFeedback):
            view_base.require_base(proof.identity)
        for i in range(52,61):
            emit(i,10.31+(i-51)*.00004,99.84625+(i-51)*.05)
        self.assertEqual(tracker.current(10.3105,100.3105)['relay_sequence'],60)

    def test_three_fresh_lanes_in_any_order(self):
        initial=deepcopy(self.state)
        for stage in ('scan','camera','gun'):
            for order in permutations(('raw','arbiter','odom')):
                with self.subTest(stage=stage,order=order):
                    self.now.return_value=10.
                    self.state=deepcopy(initial)
                    proof=self.witnessed(stage)
                    original=proof.path.read_bytes()
                    self.assertFalse(proof.check(planning=True))
                    for i,lane in enumerate(order):
                        self.arrive(proof,lane)
                        proof._refresh()
                        if i<2:self.assertEqual(proof.path.read_bytes(),original)
                    self.assertEqual(view_base.require_base(proof.identity),proof.identity)
                    self.assertEqual(proof.recovered,1)

    def test_hidden_motion_or_lost_controller_record_never_restores_proof(self):
        proof=self.witnessed()
        for lane in ('raw','odom','arbiter'):self.arrive(proof,lane)
        prior=self.state['arbiter']['parking_witness']
        for change in (None,dict(prior,since=10.2)):
            self.state['arbiter']['parking_witness']=change
            with self.assertRaises(RuntimeError):proof._refresh()
        self.state['arbiter']['parking_witness']=prior
        self.state['raw_odom']['pose']=[2.001,1.,0.]
        with self.assertRaises(RuntimeError):proof._refresh()
        self.assertEqual(proof.recovered,0)

    def test_fresh_tail_waits_for_controller_and_rejects_missing_relay(self):
        proof=self.witnessed()
        for lane in ('raw','odom','arbiter'):self.arrive(proof,lane)
        w=self.state['arbiter']['parking_witness']
        w.update(relay_sequence=58,source_stamp=100.16)
        proof._refresh()
        self.assertEqual(proof.recovered,0)
        self.state['raw_odom']['relay_still_from']=60
        with self.assertRaises(RuntimeError):proof._refresh()
        self.assertEqual(proof.recovered,0)

    def test_late_feedback_does_not_renew_itself(self):
        proof=self.witnessed()
        original=proof.path.read_bytes()
        proof._refresh()
        self.now.return_value=10.79
        proof._refresh()
        self.now.return_value=10.795
        with self.assertRaises(RuntimeError):proof._refresh()
        self.assertEqual(original,proof.path.read_bytes())

    def test_cancel_while_queue_drains(self):
        proof=self.witnessed()
        proof._refresh()
        self.ticket.unlink()
        self.assertFalse(proof.can_drain())
        with self.assertRaises(RuntimeError):proof._refresh()

    def test_gun_waits_for_fresh_callback_without_extending_old_proof(self):
        proof = self.delayed('gun')
        with self.assertRaisesRegex(view_base.ExpiredFeedback, '仲裁输出 237.1.*快照年龄 34.1.*仲裁输出 271.1'):
            view_base.require_base(proof.identity)  # Motion is always strict.
        self.assertIs(proof.check(planning=True), False)
        def refresh(delay):
            self.now.return_value += delay
            self.fresh_sample()
            proof._refresh()
        with patch.object(view_base.time, 'sleep', side_effect=refresh) as wait:
            self.assertEqual(view_base.require_base(proof.identity, planning=True), proof.identity)
            wait.assert_called_once()
        self.assertEqual(proof.recovered, 1)
        self.assertGreater(proof.last['arbiter']['output_monotonic_s'], 10.)

    def test_scan_cannot_wait_after_consumption(self):
        proof = self.delayed('scan')
        self.assertIs(proof.check(planning=True), False)
        self.scan.unlink()
        with self.assertRaises(view_base.ExpiredFeedback):
            proof.check(planning=True)
        write_json(self.report, dict(invocation='trial', outcome='locked', ready_for_test=True,
                                     base_identity=proof.identity, lock_phase=0, cycle_id='cycle'))
        write_json(self.root/'workflow_cycle.json', dict(status='started', cycle_id='cycle'))
        with self.assertRaises(view_base.ExpiredFeedback):  # Old Home report cannot mask a moving scan.
            proof.check(planning=True)

    def test_first_precheck_accepts_only_a_matching_replacement(self):
        proof = self.delayed('scan')
        self.fresh_sample()
        with patch.object(view_base.time, 'sleep', side_effect=lambda _: proof._refresh()):
            self.assertEqual(view_base.require_base(planning=True), proof.identity)

    def test_changed_source_on_first_precheck_is_rejected(self):
        proof = self.delayed('scan')
        self.fresh_sample()
        self.state['arbiter']['instance_id'] = 'other'
        def replace(_):
            write_json(proof.path, view_base.evidence(self.state, 'trial'))
        with patch.object(view_base.time, 'sleep', side_effect=replace):
            with self.assertRaisesRegex(RuntimeError, '停稳区间'):
                view_base.require_base(planning=True)

    def test_camera_preflight_cannot_wait_after_consumption(self):
        proof = self.delayed('camera')
        self.assertIs(proof.check(planning=True), False)
        reserved = self.ticket.rename(self.ticket.with_suffix('.test-preflight'))
        self.assertIs(proof.check(planning=True), False)
        reserved.unlink()
        with self.assertRaises(view_base.ExpiredFeedback):
            proof.check(planning=True)

    def test_ticket_consumed_during_wait_cannot_resume(self):
        proof = self.delayed('gun')
        self.fresh_sample()
        def consumed(_):
            proof._refresh()
            self.ticket.unlink()
        with patch.object(view_base.time, 'sleep', side_effect=consumed):
            with self.assertRaises(view_base.ExpiredFeedback):
                view_base.require_base(proof.identity, planning=True)

    def test_mismatched_camera_feedback_or_insertion_cannot_wait(self):
        proof = self.delayed('gun')
        write_json(self.root/'latest_camera_execution_feedback.json', dict(
            stage='camera', status='verified', plan_id='other', passed=True))
        with self.assertRaises(view_base.ExpiredFeedback):
            proof.check(planning=True)
        write_json(self.ticket, dict(json.loads(self.ticket.read_text()), stage='insertion'))
        with self.assertRaises(view_base.ExpiredFeedback):
            proof.check(planning=True)

    def test_timeout_uses_oldest_source_and_never_renews_on_read(self):
        proof = self.delayed('gun')
        initial = proof.path.read_bytes()
        def advance(delay):
            self.now.return_value += delay
        with patch.object(view_base.time, 'sleep', side_effect=advance):
            with self.assertRaises(view_base.ExpiredFeedback):
                view_base.require_base(proof.identity, planning=True)
        self.assertAlmostEqual(self.now.return_value, 10.-.23706+.5)
        self.assertEqual(proof.path.read_bytes(), initial)

    def test_new_sample_requires_continuity_stillness_and_same_owner(self):
        proof = self.delayed('gun')
        self.fresh_sample()
        fresh = self.state
        for fields in (dict(parking_continuous_since=10.001), dict(velocity=[.1, 0.]),
                       dict(arbiter=dict(fresh['arbiter'], instance_id='other')),
                       dict(arbiter=dict(fresh['arbiter'], output_w_rad_s=.05)),
                       dict(raw_odom=dict(fresh['raw_odom'], velocity=[0., .1, 0.]))):
            with self.subTest(fields=fields):
                self.state = dict(fresh, **fields)
                with self.assertRaises(RuntimeError):
                    proof._refresh()
                self.assertEqual(proof.recovered, 0)


class StationParkingTests(unittest.TestCase):
    def test_approach_speed_is_bounded_and_requires_fresh_pose(self):
        state = dict(goal_target=(0., 0., 0.), pose_age=.1)
        for distance, speed in ((1., .25), (.85, .25), (.55, .17), (.25, .09), (.1, .09)):
            state['pose'] = (0., distance, 0.)
            self.assertAlmostEqual(speed_limit(state), speed)
        self.assertEqual(speed_limit(dict(state, pose_age=1.01)), 0.)
        self.assertEqual(speed_limit(dict(state, pose=None)), 0.)

    def report(self, pose, **changes):
        state = dict(localization_epoch='location', map_sha256='map', map_grid_sha='grid',
                     navigation_id='goal', pose_age=.1, alignment_age=.1, scan_age=.1,
                     pose_stamp=100., pose=pose, arbiter={}, goal_status=4,
                     raw_odom=dict(velocity=[0., 0., 0.]))
        session = SimpleNamespace(phase='outbound_stopped', map_sha='map', goal_id='goal', arrived_at=9.)
        check = ParkingCheck((0., 0., 0.), state)
        check.observe(dict(state, **changes), session, 'map', 10.)
        return check.report

    def test_position_and_heading_must_both_be_within_limits(self):
        self.assertEqual(self.report((.10, 0., math.radians(5.99)))['state'], 'within')
        self.assertEqual(self.report((.08, .08, 0.))['state'], 'outside')
        self.assertEqual(self.report((0., 0., math.radians(-6.01)))['state'], 'outside')

    def test_stale_or_mismatched_localization_cannot_report_success(self):
        for change in (dict(scan_age=.51), dict(localization_epoch='new'), dict(navigation_id='other')):
            with self.subTest(change=change):
                self.assertEqual(self.report((0., 0., 0.), **change)['state'], 'unknown')


if __name__ == '__main__':
    unittest.main(verbosity=2)
