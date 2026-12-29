"""Execute the candidate methods with a fake clock. No ROS, device or file writes."""
import ast
import io
import json
import math
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch


def definitions(name, scope):
    path=Path(__file__).resolve().parents[1]/'patches/jetson/nova2_tools'/(name+'.py')
    tree=ast.parse(path.read_text())
    tree.body=[item for item in tree.body if isinstance(item,(ast.FunctionDef,ast.ClassDef))]
    exec(compile(tree,str(path),'exec'),scope)


class Deadline(unittest.TestCase):
    def setUp(self):
        self.now=0.
        self.clock=NS(time=lambda:1000+self.now,monotonic=lambda:200+self.now)
        self.scope=dict(Node=object,math=math,json=json,time=self.clock,rclpy=Mock(),print=Mock())
        definitions('panel_steps',self.scope)
        definitions('execute_pending_trajectory',self.scope)
        self.node=object.__new__(self.scope['Executor'])
        step=self.node.panel_step=object.__new__(self.scope['PanelStep'])
        step.confirmed_at=None
        step.attempted=False
        step.plan={'planned_at':1000.}
        step.grant={'approved_at':200.}
        self.client=Mock(srv_name='GetAngle')
        self.client.wait_for_service.return_value=True
        self.future=self.client.call_async.return_value
        self.future.done.return_value=False
        self.scope['rclpy'].spin_until_future_complete.side_effect=self.wait

    def wait(self,*args,timeout_sec):
        self.now+=timeout_sec
        return False

    def test_discovery_stops_at_earlier_of_plan_and_panel_deadline(self):
        self.client.wait_for_service.side_effect=self.wait
        for grant,elapsed in ((200.,15.),(80.75,.75)):
            self.now=0.
            self.node.panel_step.grant['approved_at']=grant
            with self.assertRaisesRegex(RuntimeError,'过期'):
                self.node.read_service(self.client,None)
            self.assertEqual(self.now,elapsed)
            self.client.call_async.assert_not_called()

    def test_no_second_query_after_slow_discovery(self):
        def discover(timeout_sec):
            self.now+=timeout_sec-.25 if timeout_sec>1 else timeout_sec
            return timeout_sec>1
        self.client.wait_for_service.side_effect=discover
        with self.assertRaisesRegex(RuntimeError,'过期'):
            self.node.read_service(self.client,None)
        self.assertEqual(self.now,15.)
        self.client.call_async.assert_called_once()
        self.future.cancel.assert_called_once()

    def test_late_success_or_expired_during_call_never_passes(self):
        self.future.done.return_value=True
        self.now=14.875
        self.scope['rclpy'].spin_until_future_complete.side_effect=lambda *a,**kw:self.wait(timeout_sec=.25)
        with self.assertRaisesRegex(RuntimeError,'过期'):
            self.node.read_service(self.client,None)
        self.now=14.875
        self.future.done.return_value=False
        self.client.call_async.side_effect=lambda request:self.wait(timeout_sec=.25) or self.future
        with self.assertRaisesRegex(RuntimeError,'过期'):
            self.node.read_service(self.client,None)
        self.future.cancel.assert_called_once()

    def test_cli_and_post_dispatch_endpoint_keep_both_attempts(self):
        step=self.node.panel_step
        step.attempted=True
        for self.node.panel_step in (None,step):
            self.now=30.
            self.client.reset_mock()
            with self.assertRaisesRegex(RuntimeError,'两次查询'):
                self.node.read_service(self.client,None)
            self.assertEqual(self.now,40.)
            self.assertEqual(self.client.call_async.call_count,2)

    def test_fresh_success_returned_once(self):
        self.future.done.return_value=True
        self.scope['rclpy'].spin_until_future_complete.side_effect=None
        self.assertIs(self.node.read_service(self.client,None),self.future.result.return_value)
        self.client.call_async.assert_called_once()
        self.future.cancel.assert_not_called()

    def test_action_discovery_limited_before_reading_robot(self):
        step=self.node.panel_step
        step.plan.update(stage='camera',joint_names=[],points=[dict(positions=[],time_from_start=dict(sec=1,nanosec=0))])
        pending=Mock()
        pending.read_text.return_value=json.dumps(step.plan)
        self.scope.update(PENDING=pending,open=Mock(),fcntl=Mock(LOCK_EX=2,LOCK_NB=4),validate=Mock(),
                          JointTrajectory=lambda:NS(points=[]),JointTrajectoryPoint=lambda:NS(time_from_start=NS()),
                          os=NS(environ={'CHARGE_SCAN_TEST':'1','CHARGE_ROBOT_FAST_TEST':'1'}))
        self.node.client=Mock()
        self.node.client.wait_for_server.side_effect=self.wait
        self.node.check_robot_ready=Mock()
        self.now=14.75
        with patch.dict('sys.modules',panel_steps=NS(PanelStep=lambda *args:step)):
            with self.assertRaisesRegex(RuntimeError,'过期'):self.node.run()
        self.assertEqual(self.now,15.)
        self.node.check_robot_ready.assert_not_called()
        self.node.client.send_goal_async.assert_not_called()
        pending.replace.assert_not_called()

    def test_terminal_distinguishes_no_attempt_without_changing_receipt_contract(self):
        node=Mock(dispatched_gun={'plan_id':'gun'})
        node.run.side_effect=RuntimeError('过期')
        self.scope.update(Executor=lambda:node,atomic_json=Mock(),PENDING=Mock(),print=print)
        self.scope['PENDING'].with_name.return_value.read_text.return_value='{}'
        for attempted,label in ((False,'枪头预备未下发'),(True,'EXECUTION_UNCONFIRMED')):
            node.panel_step.attempted=attempted
            with patch.dict('sys.modules',panel_steps=Mock()),redirect_stdout(io.StringIO()) as out:
                self.assertEqual(self.scope['main'](),2)
            self.assertIn(label,out.getvalue())
            self.assertEqual(self.scope['atomic_json'].call_args.args[1]['status'],'execution_unconfirmed')


if __name__=='__main__':unittest.main()
