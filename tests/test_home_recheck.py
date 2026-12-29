"""Exercise the Home-only handoff and the one-use observation without ROS."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

TOOLS = Path(__file__).resolve().parents[1]/'patches/jetson/nova2_tools'
sys.path.insert(0, str(TOOLS))
import view_scan
import workflow_progress as progress
from charging_robot.arm import view_base
with patch.dict(sys.modules, view_base=view_base):
    import view_trial as trial


class HomeRecheck(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.session = self.root/'panel.json'
        token = 'a'*32
        self.base = dict(invocation=token, owner='parked')
        self.report = dict(cycle_id='one', invocation=token, ready_for_test=True,
                           outcome='locked', lock_phase=0, legs=[], base_identity=self.base,
                           lock_at=9., lock_samples=[dict(at=9.,matrix=np.eye(4).tolist())])
        self.path = self.root/f'view-trial-{token}.json'
        self.req = self.root/'latest_camera_plan_request.json'
        self.failed = dict(stage='camera', request_id='new', requested_at=100.,
                           status='failed', cycle_id='one', error='lost', unstable_home=token)
        self.req.write_text(json.dumps(self.failed))
        self.path.write_text(json.dumps(self.report))
        (self.root/'workflow_cycle.json').write_text(json.dumps(dict(cycle_id='one',status='started')))
        self.ticket = self.session.with_suffix('.test-step')
        self.scan = self.session.with_suffix('.scan-once')
        self.ticket.write_text(json.dumps(dict(kind='panel_test', identity=self.base,
                                               approved_at=1., stage='camera')))
        self.scan.write_text(json.dumps(dict(kind='single_observation_130_150',
                                             identity=self.base, approved_at=1.)))
        for p in (patch.object(trial,'ROOT',self.root),
                  patch.multiple(progress,ROOT=self.root,ATTEMPT=self.root/'attempt.json'),
                  patch.dict(os.environ,CHARGE_VIEW_BASE=str(self.session),
                             CHARGE_VIEW_INVOCATION=token, CHARGE_SCAN_TEST='1'),
                  patch.dict(sys.modules,view_base=view_base),
                  patch.object(view_base,'require_base',return_value=self.base),
                  patch.object(trial.time,'monotonic',return_value=10.)):
            p.start()
            self.addCleanup(p.stop)

    def test_only_typed_failure_can_reopen_one_unused_observation(self):
        progress.ATTEMPT.write_text(json.dumps(dict(started_at=99.)))
        with self.assertRaises(SystemExit) as result:
            progress.wait('camera')
        self.assertEqual(result.exception.code,75)
        self.assertEqual(trial.recover_home(self.base,'new'),self.report)
        self.assertFalse(self.path.exists())
        self.assertEqual(json.loads(self.req.read_text())['status'],'invalid')
        self.assertTrue(self.ticket.exists())
        self.assertEqual(trial.consume_approval(self.base),1.)
        with self.assertRaises(RuntimeError):
            trial.consume_approval(self.base)

    def test_no_reopen_on_other_failure_or_pending_motion(self):
        progress.ATTEMPT.write_text(json.dumps(dict(started_at=99.)))
        self.req.write_text(json.dumps(dict(self.failed,unstable_home=None)))
        with self.assertRaisesRegex(RuntimeError,'lost'):
            progress.wait('camera')
        for fields in (dict(unstable_home=None),dict(request_id='other'),dict(cycle_id='older'),
                       dict(stage='gun'),dict(status='planning')):
            self.req.write_text(json.dumps(dict(self.failed,**fields)))
            with self.assertRaises(RuntimeError):
                trial.recover_home(self.base,'new')
        self.req.write_text(json.dumps(self.failed))
        (self.root/'pending_trajectory.json').touch()
        with self.assertRaises(RuntimeError):
            trial.recover_home(self.base,'new')
        self.assertTrue(self.path.exists())

    def test_expired_spent_or_different_approval_cannot_be_reused(self):
        for fields in (dict(home_recheck=True),dict(legs=[{}]),dict(lock_phase=2)):
            self.path.write_text(json.dumps(dict(self.report,**fields)))
            with self.assertRaises(RuntimeError):
                trial.recover_home(self.base,'new')
        self.path.write_text(json.dumps(self.report))
        with patch.object(trial.time,'monotonic',return_value=46.01), self.assertRaises(RuntimeError):
            trial.recover_home(self.base,'new')
        self.ticket.write_text(json.dumps(dict(json.loads(self.ticket.read_text()),stage='gun')))
        with self.assertRaises(RuntimeError):
            trial.recover_home(self.base,'new')
        self.scan.unlink()
        with self.assertRaises(RuntimeError):
            trial.recover_home(self.base,'new')

    def test_old_panel_confirmation_cannot_use_new_contact_branch(self):
        with self.assertRaises(RuntimeError):
            trial.consume_approval(self.base,contacts=True)
        approval=json.loads(self.scan.read_text())
        self.scan.write_text(json.dumps(dict(approval,contact_hint=True)))
        self.assertEqual(trial.consume_approval(self.base,contacts=True),1.)
        with self.assertRaises(RuntimeError):
            trial.consume_approval(self.base,contacts=True)

    def test_jitter_only_when_recent_measurements_still_match(self):
        rows = [dict(at=9.1+.11*i, phase=0, processed=True, clear=True, coverage=True,
                     pending=False, full=None if i in (2,7) else np.eye(4).tolist()) for i in range(9)]
        def check(frames):
            view_scan.check_home_jitter(self.report,frames,np.eye(4))
        with self.assertRaises(view_scan.UnstableHome):
            check(rows)
        shifted = np.eye(4)
        shifted[0,3] = .004
        for changes in (dict(reason='ambiguous_depth_regions'),dict(dark_regions=2),
                        dict(coverage=False),dict(full=shifted.tolist()),dict(phase=2)):
            check(rows[:3]+[dict(rows[3],**changes)]+rows[4:])
        check(rows[:7]+[dict(rows[7],full=np.eye(4).tolist()),rows[8]])
        check([dict(row,full=None) for row in rows])
        with patch.object(trial.time,'monotonic',return_value=10.5):
            check(rows)
            check(rows+[dict(rows[-1],at=10.1+.1*i) for i in range(4)])

    def test_single_lost_frame_defers_to_live_planner_and_keeps_depth_check(self):
        self.session.write_text('{"scan_test":true}')
        self.req.write_text('{"status":"invalid"}')
        node = NS(guard=NS(adapter={},idle=Mock()),feed=dict(EnableStatus=1,q_actual=[0.]*6))
        view = view_scan.ScanGate(self.root/'unused','test')
        view.last = dict(phase=0,clear=True,coverage=True,nearest_mm=300.,full=None)
        original = self.report['lock_samples']
        with patch.object(view,'read'), patch.object(trial,'precheck',return_value=self.base):
            self.assertTrue(trial.ready_for_test(node,view,self.report,self.base,'one'))
            self.assertIs(self.report['lock_samples'],original)
            view.last['nearest_mm'] = 180.
            view.last['near_px'] = [0,0]
            with self.assertRaisesRegex(RuntimeError,'深度保护'):
                trial.ready_for_test(node,view,self.report,self.base,'one')

    def test_shell_routing_cannot_repeat(self):
        # Load just this function. All dependencies below are shell fakes.
        body = (TOOLS/'charge_robot.sh').read_text().split('  replan() {',1)[1].split('\n}',1)[0]
        fake = r'''
clear_pending() { :; }
source_env() { :; }
pid_for() { :; }
open_terminal() { echo planner; }
python3() {
  case "$1 $2" in
    */plan_flow_guard.py\ begin) echo new ;;
    */workflow_progress.py\ wait) count=$((count+1)); if [[ $count -eq 1 ]]; then return "$first"; else return "$second"; fi ;;
    */view_trial.py\ --recover-home) [[ "$3" == new ]] || return 2; echo recover ;;
  esac
}
count=0
'''
        for linked,first,second,expected,tries in [(1,75,0,0,2),(1,75,75,2,2),
                                                   (1,2,0,2,1),(0,75,0,2,1),(1,0,0,0,1)]:
            env=dict(CHARGE_SCAN_TEST=str(linked),first=str(first),second=str(second),PATH='/nonexistent')
            r=subprocess.run(['/bin/bash','-c',fake+'\nreplan() {'+body+'\n}\nreplan'],
                             env=env,capture_output=True,text=True,timeout=3)
            self.assertEqual((r.returncode, r.stdout.splitlines().count('planner'),
                              r.stdout.splitlines().count('recover')), (expected,tries,tries-1),r.stderr)


if __name__=='__main__':
    unittest.main(verbosity=2)
