"""Stationary socket selection and post-plan confirmation, without camera or ROS."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'patches/jetson/nova2_tools'))
from view_scan import ScanGate


def frame(at, u=372., v=239., **changes):
    sample = dict(at=at, phase=0, optics=[607.,606.,324.,246.], dark_regions=1,
                  mouth=[u,v], reason='selected')
    sample.update(changes)
    return sample


def missed(at, reason='missing_plate_plane'):
    return frame(at, mouth=None, reason=reason)


class ObservationHintTests(unittest.TestCase):
    def hint(self, rows, age=.05, **kwargs):
        gate = ScanGate('unused', 'test')
        gate.results.extend(rows)
        with patch('view_scan.time.monotonic', return_value=rows[-1]['at']+age):
            return gate.home_hint(0., **kwargs)

    def setUp(self):
        self.home = [frame(1.+.15*i) for i in range(6)]
        self.plan = dict(planned_hint=self.hint(self.home), planned_at=9.28)

    def test_valid_initial_group_still_requires_six_real_observations_and_point_seven_seconds(self):
        for rows in ([frame(1.+.16*i) for i in range(5)],
                     [frame(1.+.1*i) for i in range(6)],
                     [*self.home[:-1], missed(1.75)],
                     [*self.home, missed(1.82)]):
            with self.subTest(last=rows[-1]), self.assertRaises(ScanGate.HintPending):
                self.hint(rows)
        self.assertEqual(self.plan['planned_hint']['direction'], 'forward')

    def test_brief_mixed_fit_misses_do_not_count_as_observations(self):
        rows = [frame(1.),frame(1.1),frame(1.2),missed(1.3),missed(1.4,'missing_signed_d_profile'),
                missed(1.5),missed(1.6),frame(1.682),frame(1.782),frame(1.882)]
        hint = self.hint(rows)
        self.assertEqual((hint['direction'], hint['samples'], hint['reconfirm_gap_ms']), ('forward',6,482))
        for changes in (dict(dark_regions=0),dict(dark_regions=2),dict(reason='ambiguous_depth_regions'),
                        dict(reason='ambiguous_visual_regions'),dict(reason='unknown')):
            altered = rows.copy()
            altered[4] = dict(rows[4],**changes)
            with self.subTest(changes=changes), self.assertRaises(ScanGate.HintPending):
                self.hint(altered)

    def test_after_plan_only_fresh_measurements_contribute(self):
        old = self.home + [frame(9.1),frame(9.2),frame(9.28)]
        for new in ([],[frame(9.4)],[frame(9.4),frame(9.5)],
                    [frame(9.3),frame(9.32),frame(9.33)]):
            with self.subTest(count=len(new)), self.assertRaises(ScanGate.HintPending):
                self.hint(old+new, **self.plan)
        result = self.hint(old+[frame(9.4),frame(9.5),frame(9.6)], **self.plan)
        self.assertEqual((result['samples'],result['at']), (3,9.6))

    def test_post_plan_reconfirmation_after_482_ms_requires_another_new_mouth(self):
        # Recorded gap, synthetic image centers. A single new hit cannot authorize a route.
        rows = [frame(9.4),frame(9.5),missed(9.6),missed(9.7,'missing_signed_d_profile'),
                missed(9.8),missed(9.9),frame(9.982)]
        with self.assertRaises(ScanGate.HintPending):
            self.hint(rows, **self.plan)
        recovered = self.hint(rows+[frame(10.082)], **self.plan)
        self.assertEqual((recovered['samples'], recovered['reconfirm_gap_ms']), (3,482))

    def test_uninterrupted_full_group_can_straddle_end_of_planning(self):
        rows=[frame(8.6+.1*i) for i in range(9)]
        with self.assertRaises(ScanGate.HintPending):
            self.hint(rows[:-2], **self.plan)
        self.assertEqual(self.hint(rows, **self.plan)['direction'],'forward')
        rows[4]=missed(9.)
        with self.assertRaises(ScanGate.HintPending):
            self.hint(rows, **self.plan)

    def test_1081_ms_miss_needs_an_independent_fresh_group(self):
        rows = self.home + [missed(1.75+.1*i) for i in range(1,11)] + [frame(2.831)]
        with self.assertRaises(ScanGate.HintPending):
            self.hint(rows)
        new = rows + [frame(2.831+.15*i) for i in range(1,6)]
        self.assertEqual(self.hint(new)['samples'],6)

    def test_stale_or_discontinuous_images_cannot_reconfirm(self):
        good = [frame(9.4),frame(9.5),frame(9.6)]
        for rows in (good+[missed(9.71)], [frame(9.4),frame(9.4),frame(9.6)],
                     [frame(9.4), frame(9.79), frame(9.9)]):
            with self.subTest(last=rows[-1]), self.assertRaises(ScanGate.HintPending):
                self.hint(rows, **self.plan)
        with self.assertRaises(ScanGate.HintPending):
            self.hint(good, age=.351, **self.plan)

    def test_one_queued_batch_cannot_hide_a_target_change(self):
        for conflict in (frame(9.4, dark_regions=2),missed(9.4,'ambiguous_visual_regions'),
                         frame(9.4, 120.),frame(9.4, v=260.)):
            rows = [conflict,frame(9.5),frame(9.6),frame(9.7)]
            with self.subTest(conflict=conflict), self.assertRaisesRegex(RuntimeError,'取消本轮') as err:
                self.hint(rows, **self.plan)
            self.assertNotIsInstance(err.exception, ScanGate.HintPending)

    def test_motion_and_direction_changes_are_not_averaged_away(self):
        for rows in ([frame(9.4,360),frame(9.5),frame(9.6,378)],
                     [frame(9.4,355),frame(9.5,360),frame(9.6,360)],
                     [frame(9.4,372,259),frame(9.5,372,254),frame(9.6,372,254)],
                     [frame(9.4),frame(9.5),frame(9.6,381)],
                     [frame(9.4,381),frame(9.5,381),frame(9.6,381)]):
            with self.subTest(last=rows[-1]), self.assertRaises(RuntimeError):
                self.hint(rows, **self.plan)

    def test_contact_layout_is_only_a_view_hint_for_the_linked_test(self):
        for u, side in [(211,'left'),(334,'forward'),(440,'right')]:
            gate = ScanGate('unused','test')
            for r in self.home:
                gate.results.append(dict(r,mouth=None,clear=True,coverage=True,full=None,pending=False,
                                         contacts=dict(center=[u,234],depth_mm=312.,score=.8)))
            with patch('view_scan.time.monotonic',return_value=1.78):
                with self.assertRaises(ScanGate.HintPending):
                    gate.home_hint(0.)
                hint=gate.test_hint(0.)
                self.assertEqual((hint['direction'],hint['contact_frames']),(side,6))
                self.assertIsNone(gate.locked(0.))
                self.assertTrue(all(r['mouth'] is None for r in gate.results))

    def test_contact_layout_rejects_bad_depth_competing_regions_and_direction_jumps(self):
        for change in [dict(clear=False),dict(coverage=False),dict(dark_regions=2),
                       dict(reason='ambiguous_depth_regions'),dict(contacts=dict(center=[382,239],depth_mm=310.)),
                       dict(contacts=dict(center=[372,239],depth_mm=350.))]:
            gate=ScanGate('unused','test')
            for r in self.home:
                gate.results.append(dict(r,mouth=None,clear=True,coverage=True,
                                         contacts=dict(center=[372,239],depth_mm=310.)))
            gate.results[2].update(change)
            with self.subTest(change=change),patch('view_scan.time.monotonic',return_value=1.79):
                with self.assertRaises(RuntimeError):
                    gate.test_hint(0.)

    def test_contact_recheck_requires_fresh_same_target_after_plan(self):
        gate=ScanGate('unused','test')
        for r in self.home:
            gate.results.append(dict(r,at=r['at']+9.,mouth=None,clear=True,coverage=True,
                                     contacts=dict(center=[372,239],depth_mm=310.)))
        first=dict(self.plan['planned_hint'],contact_depth_mm=315.)
        with patch('view_scan.time.monotonic',return_value=10.78):
            self.assertEqual(gate.test_hint(0.,planned_hint=first,planned_at=9.9)['direction'],'forward')
            for changes in (dict(contact_depth_mm=350.),dict(u=309),dict(direction='left')):
                with self.assertRaises(RuntimeError):
                    gate.test_hint(0.,planned_hint=dict(first,**changes),planned_at=9.9)
            with self.assertRaises(ScanGate.HintPending):
                gate.test_hint(0.,planned_hint=first,planned_at=10.76)


if __name__ == '__main__':
    unittest.main(verbosity=2)
