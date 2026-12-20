"""Public layout, source identity and simulated peripherals only."""
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from charging_robot.control.control_arbiter import Arbiter
from charging_robot.navigation import wall_band
from charging_robot.paths import PROJECT_ROOT as ROOT
from patches.jetson import prepare
from patches.jetson.charging_socket_vision.test_vision_1217.view_signal import ViewFeed


class PackageTests(unittest.TestCase):
    def test_pinned_inputs_in_combined_tree(self):
        files = prepare.sources()
        checks = ('nova2_tools/gun_pose_validation.py', 'nova2_tools/initial_arm_pose.yaml',
                  'nova2_ros2_ws/src/dobot_ros2_v4/dobot_rviz/urdf/nova2_robot.urdf',
                  'charging_robot_tools/calibration/hand_eye_calibration_result_ros_24mm.npz')
        source = files[Path('nova2_tools/view_path.py')][0].read_text()
        for name in checks:
            self.assertIn(files[Path(name)][1], source)
        template = Path('charging_socket_vision/model/socket_frame_and_rim_2mm_m.ply')
        code = Path('charging_socket_vision/test_vision_1217/socket_pose.py')
        self.assertIn(files[template][1], files[code][0].read_text())

    def test_installed_arm_can_import_panel_helpers(self):
        from arm_approval import LOGS, check_session
        from json_file import write_json
        from view_base import require_base
        self.assertEqual(LOGS, ROOT/'logs')
        self.assertTrue(all(map(callable, (check_session, write_json, require_base))))

    def test_camera_binding_is_required_and_must_match(self):
        sdk = SimpleNamespace(camera_info=SimpleNamespace(serial_number='serial'))
        profile = SimpleNamespace(get_device=lambda: SimpleNamespace(get_info=lambda key: 'mock-camera'))
        with patch.dict(sys.modules, pyrealsense2=sdk), patch.dict(os.environ, clear=True):
            for value in ('', 'different-camera'):
                os.environ['CHARGING_CAMERA_SERIAL'] = value
                with self.assertRaises(RuntimeError):
                    ViewFeed('a'*32, '.', profile)
            os.environ['CHARGING_CAMERA_SERIAL'] = 'mock-camera'
            self.assertEqual(ViewFeed('a'*32, '.', profile).phase, 0)

    def test_wall_profile_is_local_and_map_specific(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'wall_band.json'
            self.assertEqual(wall_band._profile(path), ('', ()))
            path.write_text(json.dumps(dict(map_sha256='f'*64, rectangles_m=[[0., 0., .10, .05]])))
            sha, band = wall_band._profile(path)
            with patch.multiple(wall_band, MAP_SHA=sha, _BAND=band):
                self.assertEqual(len(wall_band.cell_centers()), 4)
                self.assertTrue(wall_band.conflicts(sha, (0., 0., 0.)))
                self.assertFalse(wall_band.conflicts('other-map', (0., 0., 0.)))
                self.assertFalse(wall_band.conflicts(sha, (2., 0., 0.)))

    def test_station_speed_and_forward_only_do_not_leak_to_regular_goals(self):
        for station in (True, False):
            tree = 'navigate_charge.xml' if station else 'navigate_map.xml'
            controller = ET.parse(ROOT/'config'/tree).find('.//FollowPath')
            self.assertEqual(controller.get('controller_id'), 'ChargeApproach' if station else 'FollowPath')
            a = Arbiter()
            msg = dict(owner='mock', sequence=1, mode='navigation', v=0., w=0., stamp=10.)
            if station:
                msg['station_limit_m_s'] = .09
            a.receive(msg, 10., 10.)
            a.odom(0., 0., 10., 10.)
            a.navigation(.20, .04, 10.)
            self.assertAlmostEqual(a.tick(10.)[0], .09 if station else .20)
            a.navigation(-.1, 0., 10.01)
            self.assertEqual(a.tick(10.01), (0., 0.) if station else (-.1, 0.))
            self.assertIsNone(a.fault)


if __name__ == '__main__':
    unittest.main(verbosity=2)
