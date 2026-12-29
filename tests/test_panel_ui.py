"""Offscreen controls, synthetic feedback and simulated actions. No ROS or camera."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, call, patch

os.environ['QT_QPA_PLATFORM'] = 'offscreen'

from PyQt5 import QtCore as C, QtWidgets as W
from PyQt5.QtTest import QTest
from charging_robot.ui import app, arm_tools_ui


class PanelControls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt = W.QApplication.instance() or W.QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        action = Mock()
        self.denied = Mock(side_effect=AssertionError('unexpected external action'))
        for ctx in (patch.object(app, 'ROOT', Path(tmp.name)),
                    patch('socket.socket', self.denied),
                    patch('subprocess.Popen', self.denied),
                    patch.object(C.QProcess, 'start', self.denied),
                    patch.object(C.QProcess, 'startDetached', self.denied),
                    patch.object(arm_tools_ui, 'active_arm_tools', return_value=[]),
                    patch.object(app.Window, 'refresh_arm_presence', lambda self: None),
                    patch.object(app.Window, 'start_arm_tool', action)):
            ctx.start()
            self.addCleanup(ctx.stop)
        self.action = action
        self.w = w = app.Window(offline=True)
        w.timer.stop()
        w.manual_timer.stop()
        w.arm_external_active = False
        w.offline = False
        w.bridge = Mock()
        w.bridge.snapshot.return_value = {'software_stop': True, 'motion_recovery_required': True}
        w.bridge.arm_hold_snapshot.return_value = {}
        w.confirm = Mock(return_value=False)
        w.show()
        W.QApplication.processEvents()

    def tearDown(self):
        self.w.allow_close = True
        self.w.close()
        W.QApplication.sendPostedEvents(None, C.QEvent.DeferredDelete)
        self.denied.assert_not_called()

    def test_stop_is_visible_and_dispatches_once_per_click_in_both_views(self):
        w = self.w
        w.arm_waiting_hold = True
        w.docking_active = True
        for i, (size, camera) in enumerate([((1100, 760), False), ((1850, 1016), True)], start=1):
            w.resize(*size)
            w.camera_button.setChecked(camera)
            W.QApplication.processEvents()
            self.assertEqual(w.camera_page.isVisible(), camera)
            stop = w.emergency_button
            self.assertTrue(stop.isEnabled() and stop.isVisible())
            center = stop.mapTo(w, stop.rect().center())
            self.assertIs(w.childAt(center), stop)
            QTest.mouseClick(stop, C.Qt.LeftButton)
            self.assertEqual(w.bridge.emergency_stop.call_count, i)
            self.assertFalse(w.arm_waiting_hold)
            self.assertTrue(w.docking_active)
            self.assertFalse(w.release_stop_button.isEnabled())
        w.confirm.assert_not_called()
        w.bridge.release_stop.assert_not_called()
        self.action.assert_not_called()

    def test_setup_and_test_buttons_are_bound_to_the_expected_action(self):
        w = self.w
        controls = [
            (w.arm_bringup_button, call('bringup')), (w.arm_disconnect_button, call('disconnect')),
            (w.arm_enable_button, call('enable')), (w.arm_disable_button, call('disable')),
            (w.arm_test_button, call('test')), (w.arm_home_button, call('home')),
            (w.arm_observe_button, call('test', observe=True)),
        ]
        for button, expected in controls:
            button.setEnabled(True)
            button.click()
            self.assertEqual(self.action.call_args_list, [expected])
            self.action.reset_mock()
        w.arm_external_active = True
        w.update_arm_tools_ui()
        for button, _ in controls:
            self.assertFalse(button.isEnabled())
            button.click()
        self.action.assert_not_called()

    def test_camera_remembers_operator_selection_for_one_invocation(self):
        w = self.w
        w.arm_action = 'test'
        w.arm_invocation = 'session-A'
        w.arm_process = arm_tools_ui.DetachedTool(42)
        w.follow_test_camera()
        self.assertTrue(w.camera_page.isVisible())
        self.assertIsNone(w.camera_page.sock)
        w.camera_button.setChecked(False)
        w.follow_test_camera()
        self.assertFalse(w.camera_page.isVisible())
        w.arm_invocation = 'session-B'
        w.follow_test_camera()
        self.assertTrue(w.camera_page.isVisible())
        w.arm_process.active = False
        w.follow_test_camera()
        self.assertFalse(w.camera_page.isVisible())

    def test_arm_lock_and_icp_status_update_independently(self):
        w = self.w
        w.arm_status_path = w.logdir / 'arm-tool-session-A.json'
        w.arm_observe = True
        w.arm_invocation = 'session-A'
        w.arm_live = Mock()
        w.arm_live.read.return_value = dict(protection='locked', icp='ready', direction='right', forward_mm=70)
        w.update_arm_tools_ui()
        lock, icp = w.arm_lock_label.text(), w.arm_icp_label.text()
        self.assertIn('锁', lock)
        self.assertIn('右前', icp)
        self.assertIn('70', icp)
        w.arm_live.read.return_value = dict(protection='locked', icp='locked')
        w.update_arm_tools_ui()
        self.assertEqual(w.arm_lock_label.text(), lock)
        self.assertIn('锁定', w.arm_icp_label.text())
        w.arm_live.read.return_value = {}
        w.update_arm_tools_ui()
        self.assertNotEqual(w.arm_lock_label.text(), lock)
        self.assertNotIn('已锁定', w.arm_icp_label.text())

    def test_linked_caption_tracks_feedback_without_starting_a_test(self):
        w = self.w
        for snapshot, label in (({}, '独立 TEST'), ({'odom_age': .1}, '联动 TEST'), ({}, '独立 TEST')):
            w.bridge.arm_hold_snapshot.return_value = snapshot
            w.update_arm_tools_ui()
            self.assertEqual(w.arm_test_button.text(), label)
        self.action.assert_not_called()

    def test_header_keeps_the_two_power_readings_independent(self):
        w = self.w
        w.latest = dict(scan_age=.1, scan_hz=8., odom_age=2., pose_age=.1,
                        power=dict(status='stale', voltage=24.), power48=dict(status='fresh', voltage=47.9))
        w.update_readouts()
        scan, odom, pose, base, raw = (value.value.text() for value in w.readings)
        self.assertEqual(scan, '8.0 Hz')
        self.assertNotEqual(odom, pose)
        self.assertEqual((base, raw), ('已过期', '47.90 V'))

    def test_navigation_error_is_visible_without_hiding_stop_or_recovery(self):
        w = self.w
        w.resize(1100, 760)
        self.assertFalse(w.nav_failure_note.isVisible())
        w.latest = w.bridge.snapshot()
        w.update_navigation_ui()
        w.backend = Mock()
        w.backend.readAllStandardOutput.return_value = b'Starting point in lethal space!\n'
        w.process_output(w.backend)
        w.backend = None
        W.QApplication.processEvents()
        self.assertTrue(w.nav_failure_note.isVisible())
        self.assertIn('起点', w.nav_failure_note.text())
        for button in (w.emergency_button, w.release_stop_button):
            self.assertTrue(button.isVisible() and button.isEnabled())
            self.assertIs(w.childAt(button.mapTo(w, button.rect().center())), button)

    def test_switching_maps_removes_the_old_pose_label(self):
        w = self.w
        maps = app.ROOT / 'maps'
        for label, origin in (('A', 0), ('B', 1)):
            (maps / (label + '.pgm')).write_bytes(b'P5\n32 32\n255\n' + bytes([253]) * 1024)
            (maps / (label + '.yaml')).write_text(
                f'image: {label}.pgm\nresolution: 0.05\norigin: [{origin}, 0, 0]\n')
        self.assertTrue(w.load_map(maps / 'A.yaml'))
        w.initial_map = (w.document.yaml_path, w.document.fingerprint)
        w.initial_pose = (.5, .5, 0.)
        w.repaint_map()
        self.assertTrue(any(text == '初始位姿' for _, text, *_ in w.canvas._labels))
        self.assertTrue(w.load_map(maps / 'B.yaml'))
        self.assertIsNone(w.initial_pose)
        self.assertFalse(w.canvas._labels)


if __name__ == '__main__':
    unittest.main(verbosity=2)
