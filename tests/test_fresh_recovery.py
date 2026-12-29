"""Offline parking handoff with real ticket files and a synthetic panel clock."""
import json
import unittest
from unittest.mock import patch

import test_panel_feedback
from charging_robot.arm import view_base
from charging_robot.shared.json_file import write_json


class FreshRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.panel = test_panel_feedback.ParkingProofTests()
        self.panel.setUp()
        self.addCleanup(self.panel.doCleanups)
        self.proof = self.panel.witnessed()
        self.original = self.proof.path.read_bytes()

    def arrive(self, age=.245, sequence=60):
        panel = self.panel
        for lane in ('raw', 'odom', 'arbiter'):
            panel.arrive(self.proof, lane)
        ros = panel.now.return_value + 90.
        stamp = ros - age
        panel.state.update(ros_now=ros, odom_age=age, odom_source_stamp=stamp)
        panel.state['raw_odom_timing']['source_stamp'] = stamp
        panel.state['raw_odom'].update(source_stamp=stamp, relay_sequence=sequence, relay_received_ros=stamp+.01)
        panel.state['arbiter']['parking_witness'].update(source_stamp=stamp, relay_sequence=sequence)

    def delayed_check(self, change=None):
        caught_up = self.proof._caught_up
        def check(sample):
            ready = caught_up(sample)
            self.panel.now.return_value += .006
            if change:
                change()
            return ready
        with patch.object(self.proof, '_caught_up', side_effect=check):
            self.proof._refresh()

    def test_245_plus_6_ms_skips_only_this_packet(self):
        proof = self.proof
        self.arrive()
        previous = proof.last
        self.delayed_check()
        self.assertIs(proof.last, previous)
        self.assertEqual(proof.path.read_bytes(), self.original)
        self.assertIsNone(proof.last_recovery)
        self.assertEqual(proof.recovered, 0)
        self.assertFalse(proof.check(planning=True))
        with self.assertRaises(view_base.ExpiredFeedback):
            proof.check()
        with self.assertRaises(view_base.ExpiredFeedback):
            view_base.require_base(proof.identity)
        self.panel.now.return_value += .04
        self.arrive(.05, 61)
        proof._refresh()
        self.assertEqual(view_base.require_base(proof.identity), proof.identity)
        self.assertEqual(proof.recovered, 1)
        self.assertEqual(proof.last_recovery['current_sequence'], 61)
        self.assertIsNone(proof.waiting)

    def test_original_deadline_wins_even_if_replacement_is_fresh(self):
        self.panel.now.return_value = 10.79  # Original source deadline 10.7948.
        self.arrive(.05)
        with self.assertRaises(view_base.ExpiredFeedback):
            self.delayed_check()
        self.assertEqual(self.proof.path.read_bytes(), self.original)

    def test_discard_does_not_start_another_wait(self):
        self.arrive()
        self.delayed_check()
        self.panel.now.return_value = 10.795
        self.arrive(.05, 61)
        with self.assertRaises(view_base.ExpiredFeedback):
            self.proof._refresh()
        self.assertEqual(self.proof.path.read_bytes(), self.original)

    def test_spent_ticket_during_validation_rejects_fresh_packet(self):
        self.arrive(.05)
        with self.assertRaises(view_base.ExpiredFeedback):
            self.delayed_check(self.panel.ticket.unlink)
        self.assertEqual(self.proof.path.read_bytes(), self.original)

    def test_replaced_ticket_during_validation_cannot_wait(self):
        self.arrive()
        ticket = self.panel.ticket
        other = dict(json.loads(ticket.read_text()), approved_at=9.1)
        with self.assertRaises(view_base.ExpiredFeedback):
            self.delayed_check(lambda: write_json(ticket, other))
        self.assertEqual(self.proof.path.read_bytes(), self.original)

    def test_consumed_after_discard_revokes_in_worker(self):
        self.arrive()
        self.delayed_check()
        self.panel.ticket.unlink()
        self.arrive(.05, 61)
        with patch.object(self.proof.closed, 'wait', side_effect=[False, True]):
            self.proof._run()
        self.assertIsNotNone(self.proof.failure)
        self.assertFalse(self.proof.path.exists())
        self.assertEqual(self.proof.recovered, 0)

    def test_actual_conflict_on_late_callback_is_terminal(self):
        self.arrive()
        self.delayed_check()
        self.arrive(.05, 61)
        state = self.panel.state
        state['arbiter_age'] = .26
        for change in (dict(navigation_busy=True), dict(return_active=True),
                       dict(raw_odom=dict(state['raw_odom'], raw_epoch='other')),
                       dict(raw_odom=dict(state['raw_odom'], pose=[2.001, 1., 0.])),
                       dict(raw_odom=dict(state['raw_odom'], relay_still_from=61)),
                       dict(raw_odom=dict(state['raw_odom'], velocity=[.001, 0., 0.]))):
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                self.panel.state = dict(state, **change)
                self.proof._refresh()
        self.assertEqual(self.proof.path.read_bytes(), self.original)


class LocalContinuityTests(unittest.TestCase):
    def test_unwitnessed_replacement_still_needs_unbroken_panel_feedback(self):
        panel = test_panel_feedback.ParkingProofTests()
        panel.setUp()
        self.addCleanup(panel.doCleanups)
        proof = panel.delayed('gun')
        original = proof.path.read_bytes()
        panel.fresh_sample()
        panel.state['odom_age'] = .245
        pending = proof._pending

        def slow_lookup(expired):
            panel.now.return_value += .006
            return pending(expired)

        with patch.object(proof, '_pending', side_effect=slow_lookup):
            proof._refresh()
        self.assertEqual(proof.path.read_bytes(), original)
        panel.fresh_sample()
        panel.state['parking_continuous_since'] = 10.001
        with self.assertRaises(view_base.ExpiredFeedback):
            proof._refresh()
        self.assertEqual(proof.recovered, 0)
        self.assertEqual(proof.path.read_bytes(), original)
