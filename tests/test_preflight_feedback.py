"""Pre-dispatch handoff with the real feedback guard and synthetic ROS callbacks."""
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'patches/jetson/nova2_tools'), str(ROOT/'robot_originals/nova2_tools')]


class Node:
    def __init__(self, name):
        self.callbacks = {}
        self.stop_ready = True

    def create_subscription(self, kind, topic, callback, depth):
        if topic in self.callbacks:
            raise AssertionError('Duplicate subscription: '+topic)
        self.callbacks[topic] = callback

    def create_client(self, *args):
        return NS(service_is_ready=lambda: self.stop_ready)


ROS = {
    'rclpy': NS(), 'rclpy.node': NS(Node=Node), 'rclpy.action': NS(ActionClient=Mock),
    'control_msgs.action': NS(FollowJointTrajectory=object), 'action_msgs.msg': NS(GoalStatus=object),
    'trajectory_msgs.msg': NS(JointTrajectory=object, JointTrajectoryPoint=object),
    'moveit_msgs.srv': NS(GetPositionFK=object), 'std_srvs.srv': NS(Trigger=object),
    'std_msgs.msg': NS(String=object), 'dobot_msgs_v4.srv': NS(Stop=object, GetAngle=object,
        GetPose=object, RobotMode=object, GetErrorID=object),
    'view_base': NS(require_base=Mock(),ExpiredFeedback=type('ExpiredFeedback',(RuntimeError,),{})),
    'json_file': NS(write_json=Mock()),
}
with patch.dict(sys.modules, ROS):
    import execute_pending_trajectory as execute
    import insertion_safety as safety
    import panel_steps as steps
    from source_feedback import SourceProgress


class Preflight(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.state = Path(tmp.name)/'panel.json'
        self.now = 10.
        clock = NS(monotonic=lambda: self.now, time=lambda: self.now)
        self.modules = dict(ROS, insertion_safety=safety)
        self.modules['rclpy'].spin_once = self.spin
        for ctx in (patch.dict(sys.modules, self.modules), patch.dict(os.environ, CHARGE_SCAN_TEST='1'),
                    patch.object(safety, 'SourceProgress', lambda: SourceProgress(clock.monotonic)),
                    patch.object(safety, 'time', clock), patch.object(steps, 'time', clock)):
            ctx.start()
            self.addCleanup(ctx.stop)

    def setup_step(self, stage='camera'):
        self.now = 10.
        self.node = execute.Executor()
        self.assertFalse(self.node.callbacks)
        step = self.step = steps.PanelStep.__new__(steps.PanelStep)
        step.plan = dict(joint_names=['joint%d'%j for j in range(1,7)],
                         points=[dict(positions=np.zeros(6).tolist())], planned_at=10.)
        step.stage = stage
        step.identity = {'owner':'test'}
        step.confirmed_at = 10. if stage=='insertion' else None
        step.attempted = False
        step.grant = {'approved_at':10.}
        step.preflight = self.state.with_suffix('.test-preflight')
        step.preflight.write_text(json.dumps(step.grant))
        step.verify = Mock(side_effect=self.parking_wait)
        self.queue = [('feed',1,{}), ('adapter',1,{})]

    def parking_wait(self, *, planning):
        self.assertFalse(planning)
        self.now += .24

    def spin(self, node, timeout_sec):
        self.now += timeout_sec
        if not self.queue:
            return
        kind,tick,extra = self.queue.pop(0)
        if kind=='feed':
            topic = '/dobot_bringup_ros2/msg/FeedInfo'
            d = dict(feedback_schema=1, source_valid=True, source_session='s', controller_timer=tick,
                     source_progress_age_s=0., source_progress_monotonic_ns=int(self.now*1e9),
                     EnableStatus=1, robot_mode=5, ErrorStatus=0, CollisionStates=0,
                     q_actual=[0.]*6, qd_actual=[0.]*6)
        else:
            topic = '/charge_robot/trajectory_adapter_status'
            d = dict(protocol=4,busy=False,streaming=False,quiescent=True,stop_latched=False,
                     inflight=0,stop_epoch=1,stop_requested_monotonic=0.,source_token=['s',tick])
        node.callbacks[topic](NS(data=json.dumps(dict(d,**extra))))

    def test_waits_for_new_source_and_matching_adapter_once(self):
        self.setup_step('gun')
        self.queue.insert(0, ('adapter',0,dict(source_token=[None,None])))
        self.queue += [('feed',2,dict(source_progress_monotonic_ns=10090000000)),
                       ('feed',3,{}), ('feed',3,{}), ('adapter',2,{}), ('feed',4,{}), ('adapter',3,{})]
        self.step.ready(self.node)
        self.assertFalse(self.queue)
        self.assertEqual(len(self.node.callbacks),2)
        self.step.verify.assert_called_once()
        self.assertFalse(self.step.preflight.exists())
        result = NS(status=4, result=NS(error_code=0))
        def done(x):return NS(done=lambda:True,result=lambda:x)
        handle = NS(accepted=True, get_result_async=lambda:done(result))
        client = NS(send_goal_async=Mock(return_value=done(handle)))
        self.assertIs(self.step.send(client, 'goal'),result)
        with self.assertRaisesRegex(RuntimeError,'禁止重发'):
            self.step.send(client,'goal')
        client.send_goal_async.assert_called_once_with('goal')

    def test_missing_progress_stale_heartbeat_and_missing_stop_never_pass(self):
        for case in ('no_source','repeated','stale_adapter','stop'):
            self.setup_step()
            if case=='no_source':self.queue.clear()
            if case=='repeated':self.queue += [('feed',2,{}),('feed',2,{}),('adapter',2,{})]
            if case=='stale_adapter':self.queue += [('feed',2,{}),('feed',3,{}),('adapter',1,{})]
            if case=='stop':self.node.stop_ready=False
            with self.subTest(case=case), self.assertRaisesRegex(RuntimeError,'未收到'):
                self.step.ready(self.node)
            self.assertFalse(self.step.attempted)
            self.assertLess(self.now,12.05)

    def test_real_faults_or_changes_are_not_retried(self):
        for kind,fields in [('adapter',dict(busy=True)), ('adapter',dict(streaming=True)),
                            ('adapter',dict(stop_latched=True)), ('adapter',dict(stop_epoch=2)),
                            ('adapter',dict(feed_error='no feedback')), ('adapter',dict(source_token=['other',2])),
                            ('feed',dict(source_session='other')), ('feed',dict(CollisionStates=1)),
                            ('feed',dict(ErrorStatus=1)), ('feed',dict(EnableStatus=0)),
                            ('feed',dict(qd_actual=[.2]*6)), ('feed',dict(q_actual=[.6]*6))]:
            self.setup_step()
            self.queue += [(kind,2,fields), ('feed',3,{}), ('feed',4,{}), ('adapter',4,{})]
            with self.subTest(fields=fields), self.assertRaises(RuntimeError):
                self.step.ready(self.node)
            self.assertEqual(len(self.queue),3)
            self.assertFalse(self.step.attempted)

    def test_first_frame_cannot_bridge_a_source_timeout(self):
        self.setup_step()
        self.queue += [('feed',2,{})]+[('adapter',2,{})]*22
        self.queue += [('feed',3,{}),('adapter',3,{})]
        with self.assertRaisesRegex(RuntimeError,'未收到'):
            self.step.ready(self.node)
        self.assertFalse(self.step.attempted)

    def test_parking_wait_keeps_pumping_and_takes_new_frames(self):
        self.setup_step()
        delay=ROS['view_base'].ExpiredFeedback()
        delay.deadline=10.8
        self.step.verify.side_effect=[delay]*5+[None]
        self.queue.extend((kind,i,{}) for i in range(2,12) for kind in ('feed','adapter'))
        self.step.ready(self.node)
        self.assertGreaterEqual(self.step.guard.source.count,5)
        self.assertFalse(self.step.attempted)
        self.assertFalse(self.step.preflight.exists())

    def test_alarm_while_parking_waits_is_terminal(self):
        self.setup_step()
        delay=ROS['view_base'].ExpiredFeedback()
        delay.deadline=10.8
        self.step.verify.side_effect=delay
        self.queue += [('feed',2,dict(ErrorStatus=1)), ('feed',3,{})]
        with self.assertRaisesRegex(RuntimeError,'报警'):self.step.ready(self.node)
        self.assertFalse(self.step.attempted)
        self.assertEqual(len(self.queue),1)

    def test_insertion_still_requires_point_one_degree(self):
        self.setup_step('insertion')
        self.queue += [('feed',2,dict(q_actual=[.11]*6)), ('feed',3,{}), ('adapter',3,{})]
        with self.assertRaisesRegex(RuntimeError,'偏离轨迹起点'):
            self.step.ready(self.node)
        self.assertFalse(self.step.attempted)

    def test_age_is_not_extended_or_retried_at_dispatch(self):
        self.setup_step()
        self.queue += [('feed',2,{}), ('feed',3,{}), ('adapter',3,{})]
        self.step.ready(self.node)
        self.now += .401
        client = Mock()
        with self.assertRaisesRegex(RuntimeError,'missing/frozen'):
            self.step.send(client, 'goal')
        client.send_goal_async.assert_not_called()

    def test_plan_expires_between_preflight_and_dispatch(self):
        self.setup_step()
        self.step.plan['planned_at']=self.now-14.6
        self.queue += [('feed',2,{}), ('feed',3,{}), ('adapter',3,{})]
        self.step.ready(self.node)
        self.now+=.1
        client=Mock()
        with self.assertRaisesRegex(RuntimeError,'过期'):
            self.step.send(client,'goal')
        client.send_goal_async.assert_not_called()

    def test_cli_keeps_independent_adapter_subscription(self):
        with patch.dict(os.environ,CHARGE_SCAN_TEST=''):
            self.assertIn('/charge_robot/trajectory_adapter_status',execute.Executor().callbacks)


if __name__=='__main__':
    unittest.main(verbosity=2)
