"""Synthetic parking checks. No ROS, UI, equipment or recorded runs."""
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from charging_robot.arm import view_base
from charging_robot.navigation.station_parking import ParkingCheck, speed_limit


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
