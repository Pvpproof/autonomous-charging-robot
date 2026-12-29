"""Panel test recheck at Home. Synthetic image measurements, no camera or robot."""
from unittest import TestCase
from unittest.mock import patch

from view_scan import ScanGate


def frame(at,u=372.,v=239.,**changes):
    row=dict(at=at,phase=0,processed=True,scan=True,clear=True,coverage=True,
             optics=[607.,606.,324.,246.],dark_regions=1,mouth=[u,v],reason='selected')
    row.update(changes)
    return row


def ambiguous(at):
    return frame(at,mouth=None,reason='ambiguous_depth_regions')


class HomeDepthGap(TestCase):
    def hint(self,rows,*,panel=True,age=.04,**plan):
        gate=ScanGate('unused','offline')
        gate.results.extend(rows)
        call=gate.test_hint if panel else gate.home_hint
        with patch('view_scan.time.monotonic',return_value=rows[-1]['at']+age):
            return call(0.,**plan)

    def setUp(self):
        self.home=[frame(1.+i*.16) for i in range(6)]
        self.plan=dict(planned_hint=self.hint(self.home),planned_at=9.)
        self.prefix=[frame(8.95),frame(9.05),frame(9.12),ambiguous(9.19)]
        self.tail=[frame(9.27),frame(9.36),frame(9.45)]

    def test_recheck_counts_only_unique_mouths_after_gap(self):
        # A queued batch already contains two good post-plan observations before the gap.
        for tail in ([],self.tail[:1],self.tail[:2],[frame(9.27),frame(9.34),frame(9.41)]):
            with self.subTest(tail=tail),self.assertRaises(ScanGate.HintPending):
                self.hint(self.prefix+tail,**self.plan)
        hint=self.hint(self.prefix+self.tail,**self.plan)
        self.assertEqual((hint['direction'],hint['samples'],hint['at']),('forward',3,9.45))

    def test_recovery_must_be_current_and_same_direction(self):
        with self.assertRaises(ScanGate.HintPending):
            self.hint(self.prefix+self.tail,age=.351,**self.plan)
        # Within the 16 px center tolerance, but beyond the fixed direction boundary.
        switched=[frame(r['at'],384.) for r in self.tail]
        with self.assertRaises(RuntimeError):
            self.hint(self.prefix+switched,**self.plan)
        with self.assertRaises(ScanGate.HintPending):
            self.hint(self.prefix+[frame(9.27),frame(9.27),frame(9.45)],**self.plan)

    def test_repolling_one_packet_does_not_consume_a_second_chance(self):
        gate=ScanGate('unused','offline')
        gate.results.extend(self.prefix)
        with patch('view_scan.time.monotonic',side_effect=lambda:gate.results[-1]['at']+.04):
            for row in (None,None,*self.tail[:2]):
                if row:gate.results.append(row)
                with self.assertRaises(ScanGate.HintPending):
                    gate.test_hint(0.,**self.plan)
            gate.results.append(self.tail[-1])
            self.assertEqual(gate.test_hint(0.,**self.plan)['samples'],3)
            gate.results.clear()
            gate.results.append(ambiguous(9.53))
            with self.assertRaises(RuntimeError) as rejected:
                gate.test_hint(0.,**self.plan)
            self.assertNotIsInstance(rejected.exception,ScanGate.HintPending)

    def test_new_group_cannot_hide_an_earlier_conflict(self):
        for conflict in (ambiguous(9.09),frame(9.09,dark_regions=2),
                         frame(9.09,mouth=None,reason='ambiguous_visual_regions'),
                         frame(9.09,355.),frame(9.09,v=256.)):
            with self.subTest(conflict=conflict),self.assertRaises(RuntimeError) as rejected:
                self.hint([frame(9.03),conflict,frame(9.14),ambiguous(9.19)]+self.tail,**self.plan)
            self.assertNotIsInstance(rejected.exception,ScanGate.HintPending)

    def test_only_one_visual_region_with_valid_depth_is_eligible(self):
        for changes in (dict(dark_regions=0),dict(dark_regions=2),dict(clear=False),dict(coverage=False)):
            with self.subTest(changes=changes),self.assertRaises(RuntimeError):
                self.hint([dict(ambiguous(9.19),**changes)]+self.tail,**self.plan)

    def test_preplan_and_ordinary_entry_keep_previous_rules(self):
        for panel in (True,False):
            with self.subTest(panel=panel),self.assertRaises(ScanGate.HintPending):
                self.hint(self.home+[ambiguous(1.90)],panel=panel)
        with self.assertRaises(RuntimeError) as rejected:
            self.hint(self.prefix+self.tail,panel=False,**self.plan)
        self.assertNotIsInstance(rejected.exception,ScanGate.HintPending)
        self.assertEqual(self.hint(self.tail,panel=False,**self.plan)['samples'],3)

    def test_new_group_replaces_an_old_processing_gap_but_not_a_conflict(self):
        fresh=[frame(9.7),frame(9.8),frame(9.9)]
        self.assertEqual(self.hint([frame(9.3)]+fresh,**self.plan)['samples'],3)
        with self.assertRaises(ScanGate.HintPending):
            self.hint([frame(9.3)]+fresh[:2],**self.plan)
        for bad in (frame(9.3, u=344.),frame(9.3,dark_regions=2),
                    frame(9.3,reason='ambiguous_visual_regions')):
            with self.assertRaises(RuntimeError) as err:
                self.hint([bad]+fresh,**self.plan)
            self.assertNotIsInstance(err.exception,ScanGate.HintPending)

    def test_different_centers_preserve_one_planned_route(self):
        for sign in (1,-1):
            a,b=324.+sign*51,324.+sign*62
            side='right' if sign==1 else 'left'
            def pin(t):
                return frame(t,mouth=None,contacts=dict(center=[b,233.],depth_mm=367.))
            rim,contacts=([frame(1.+.15*i,a) for i in range(6)], [pin(1.+.15*i) for i in range(6)])
            for initial,expected in ((rim,'forward'),(contacts,side)):
                first=self.hint(initial)
                self.assertEqual(first['direction'],expected)
                plan=dict(planned_hint=first,planned_at=9.)
                check=[pin(9.1+.15*i) for i in range(6)]
                if expected==side:
                    check[2]=frame(9.4,a)
                result=self.hint(check,**plan)
                self.assertEqual(result['direction'],expected)
                self.assertTrue(result['route_held'])
                self.assertTrue(result['contact_frames'])
                with self.assertRaises(ScanGate.HintPending):
                    self.hint(check[:5],**plan)
                for change in (dict(dark_regions=2),dict(mouth=[a+40,233.]),
                               dict(contacts=dict(center=[b,233.],depth_mm=400.))):
                    wrong=check.copy()
                    wrong[3]=dict(wrong[3],**change)
                    with self.assertRaises(RuntimeError):
                        self.hint(wrong,**plan)
