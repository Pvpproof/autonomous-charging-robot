"""Coverage is never a stand-in for a pose, arrival, clearance or a live frame."""
from pathlib import Path
import json
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
from patches.jetson.charging_socket_vision.test_vision_1217.view_signal import ViewFeed
from view_scan import CoverageShortfall,ScanGate


class Guard(unittest.TestCase):
    def row(self,z,i=297):
        f=ViewFeed.__new__(ViewFeed)
        f.scan=True
        f.phase=2
        f.pair_at=100.+i/15.
        intr=dict(fx=607.,fy=606.,cx=324.,cy=246.,scale=.001)
        return f._depth(z,intr,f.pair_at,(i,i))

    def test_low_tile_matches_38_5(self):
        z=np.full((480,640),219,np.uint16)
        block=z[192:288,256:384]
        block.flat[:7557]=0
        row=self.row(z)
        self.assertEqual(row['worst_tile_rc'],[2,2])
        with self.assertRaisesRegex(CoverageShortfall,'38.5%.*第2行第2列'):
            ScanGate.require_depth(row,180.)
        # The very same coverage with a low reading anywhere is a hard fault.
        z[0,0]=176
        with self.assertRaisesRegex(RuntimeError,'近物测距') as ctx:
            ScanGate.require_depth(self.row(z),179.13)
        self.assertNotIsInstance(ctx.exception,CoverageShortfall)

    def test_full_and_central(self):
        for kind in ('full','central'):
            z=np.full((480,640),300,np.uint16)
            if kind=='full':
                z[:85,:]=0
            else:
                z[96:384:3,128:512]=0
            with self.assertRaises(CoverageShortfall):
                ScanGate.require_depth(self.row(z),255.)
            z[0,0]=184
            with self.assertRaisesRegex(RuntimeError,'近物') as ctx:
                ScanGate.require_depth(self.row(z),226.6)
            self.assertNotIsInstance(ctx.exception,CoverageShortfall)

    def test_no_return_and_unknown(self):
        row=self.row(np.zeros((480,640),np.uint16))
        for r in (row,dict(row,depth_fractions=[],min_return_mm=300)):
            with self.assertRaises(RuntimeError) as ctx:
                ScanGate.require_depth(r,150.)
            self.assertNotIsInstance(ctx.exception,CoverageShortfall)

    def test_unprocessed_gap_and_delayed_commit(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'feed.json'
            gate=ScanGate(path,'trial')
            gate.phase=2
            gate.recapture_since=110.
            gate.floor=150.
            z=np.full((480,640),219,np.uint16)
            valid=self.row(z,296)
            valid.update(processed=True,full=np.eye(4).tolist())
            z[96:192,128:214]=0
            bad=self.row(z)
            def read(row):
                temp=path.with_suffix('.tmp')
                temp.write_text(json.dumps(dict(invocation='trial',pid=7,frames=[row])))
                temp.replace(path)
                with patch('view_scan.time.monotonic',return_value=row['at']+.01):
                    gate.read()
            read(valid)
            self.assertEqual(len(gate.results),1)
            read(bad)
            self.assertFalse(gate.results)
            read(dict(bad,processed=True,full=np.eye(4).tolist()))
            self.assertFalse(gate.results)
            self.assertEqual(gate.coverage_gaps,1)
            with patch('view_scan.time.monotonic',return_value=bad['at']+.401):
                with self.assertRaisesRegex(RuntimeError,'400'):
                    gate.read()
            gate.recapture_since=None
            with self.assertRaises(CoverageShortfall):
                read(self.row(z,298))

    def test_baseline_window_does_not_accept_bad_frame(self):
        g=ScanGate('unused','offline')
        g.phase=2
        z=np.full((480,640),300,np.uint16)
        g.frames.extend(self.row(z,i) for i in range(280,297))
        z[96:192,128:214]=0
        g.frames.append(self.row(z))
        with self.assertRaises(CoverageShortfall):
            g.require_window(110.,150.)
