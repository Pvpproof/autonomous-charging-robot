"""Mock ROS messages, never start a node. Target updates must stay live without RViz."""
import importlib
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import numpy as np

class Markers(unittest.TestCase):
    def test_target_and_invalidation_with_or_without_markers(self):
        fake=NS(BridgePoseQuery=None,spin_bridge=None,Node=object,PoseStamped=Mock,Header=Mock,
                Duration=Mock,Marker=Mock(),MarkerArray=lambda:NS(markers=[]),Point=Mock)
        stubs={x:fake for x in ('bridge_getpose','rclpy.node','geometry_msgs.msg','std_msgs.msg',
                               'builtin_interfaces.msg','visualization_msgs.msg')}
        with patch.dict(sys.modules, stubs):
            bridge=importlib.import_module('pnp_v3_pose_bridge')
            b=bridge.PnPV3Bridge.__new__(bridge.PnPV3Bridge)
            b.get_clock=Mock()
            b.pose_query=NS(stopping=False)
            b.Tbg=b.Tgc=np.eye(4)
            b.plan_id,b.request_id='p','r'
            b.last_signature=b.last_invalid_reason=None
            b.robot_pose_time=time.monotonic()
            b.marker_pub,b.target_pub=Mock(),Mock()
            data=dict(frame_id=1,measurement_time_host=time.time(),pose_valid=True,
                      T_camera_from_socket=np.eye(4).tolist())
            with patch.object(bridge,'LIVE') as file, patch.object(bridge,'atomic_json') as write:
                import json
                file.read_text.return_value=json.dumps(data)
                b.marker_pub.get_subscription_count.return_value=0
                b.publish_target()
                self.assertEqual(write.call_count,2)
                self.assertTrue(write.call_args_list[0].args[1]['pose_valid'])
                self.assertEqual(b.target_pub.publish.call_count,1)
                fake.Marker.assert_not_called()
                b.marker_pub.publish.assert_not_called()
                b.marker_pub.get_subscription_count.return_value=1
                b.publish_target()
                self.assertEqual(b.target_pub.publish.call_count,2)
                self.assertEqual(len(b.marker_pub.publish.call_args.args[0].markers),3)
                file.read_text.return_value='{"pose_valid": false}'
                b.publish_target()
                self.assertEqual(write.call_args.args[1]['status'],'invalid')
                self.assertEqual(b.target_pub.publish.call_count,2)
