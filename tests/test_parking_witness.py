"""Synthetic independent parking evidence. No ROS, devices or controller calls."""
import unittest

from charging_robot.control.control_arbiter import StopWitness


def inputs(i):
    now = 10.+i*.05
    ros = now+100.
    sample = dict(source_key='source', raw_epoch='epoch', publisher_gid='driver',
                  source_stamp=ros-.03, received_at=now, pose=[2.,1.,0.], velocity=[0.,0.,0.])
    relay = dict(relay_instance='relay', relay_sequence=i+1, relay_received_ros=ros-.02)
    odom = dict(stamp=ros-.03, received=now, ros_now=ros, valid=True, xy=(2.,1.),
                quaternion=(0.,0.,0.,1.), velocity=(0.,0.,0.))
    state = dict(output_monotonic_s=now+.01, output_ros_stamp=ros+.01, output_sequence=i+1,
                 owner='panel', instance_id='arbiter', raw_source_key='source', raw_epoch='epoch',
                 driver_identity=dict(sink_gid='sink'),
                 driver_watchdog_state=dict(session='watchdog', monotonic_ns=round(now*1e9)),
                 mode='stop', fault=None, output_v_m_s=0., output_w_rad_s=0., driver_reset_pending=False,
                 raw_odom_error=None, commissioned=True, graph_ready=True, driver_gate_verified=True,
                 driver_watchdog_ready=True, raw_odom_ready=True)
    return sample, relay, odom, state


def observe(witness, i, *, sample=None, relay=None, odom=None, state=None):
    raw, envelope, feedback, status = inputs(i)
    witness.raw(dict(raw, **(sample or {})), dict(envelope, **(relay or {})), 110.+i*.05)
    witness.odom(**dict(feedback, **(odom or {})))
    return witness.output(dict(status, **(state or {})))


class StopWitnessTests(unittest.TestCase):
    def test_panel_delay_can_be_covered_only_by_independent_continuous_feedback(self):
        w = StopWitness()
        self.assertIsNone(w.output(inputs(0)[3]))
        first = observe(w,1)
        for i in range(2,14):
            self.assertEqual(observe(w,i), dict(since=first['since'], relay_sequence=i+1,
                                               source_stamp=inputs(i)[0]['source_stamp']))
        self.assertGreater(inputs(13)[3]['output_monotonic_s']-first['since'], .5)

    def test_hidden_one_frame_break_never_preserves_previous_since(self):
        cases = [
            dict(sample=dict(velocity=[0.,.0001,0.])), dict(sample=dict(pose=[2.0001,1.,0.])),
            dict(sample=dict(pose=[2.,1.,.0001])), dict(sample=dict(source_stamp=109.65913)),
            dict(sample=dict(source_stamp=109.97)), dict(sample=dict(received_at=10.31601)),
            dict(sample=dict(publisher_gid='other')), dict(sample=dict(raw_epoch='new')),
            dict(relay=dict(relay_sequence=3)), dict(relay=dict(relay_sequence=1)),
            dict(relay=dict(relay_instance='new')), dict(relay=dict(relay_received_ros=110.051)),
            dict(relay=dict(relay_received_ros=109.979)), dict(relay=dict(relay_received_ros=None)),
            dict(odom=dict(valid=False)), dict(odom=dict(stamp=109.97)), dict(odom=dict(stamp=109.7)),
            dict(odom=dict(received=10.31601)), dict(odom=dict(velocity=(.0001,0.,0.))),
            dict(odom=dict(xy=(2.,1.00001))), dict(odom=dict(quaternion=(0.,0.,0.,0.))),
            dict(odom=dict(quaternion=(0.,0.,.0001,1.))),
        ]
        for key, value in dict(owner='other', instance_id='changed', mode='return', raw_epoch='new',
                               raw_source_key='other', output_v_m_s=.0001, output_w_rad_s=-.0001,
                               driver_identity=dict(sink_gid='new'),
                               driver_watchdog_state=dict(session='other',monotonic_ns=10_050_000_000),
                               output_sequence=4, output_monotonic_s=10.32, output_ros_stamp=110.31,
                               driver_reset_pending=True, raw_odom_error='fault', commissioned=False,
                               graph_ready=False, driver_watchdog_ready=False, driver_gate_verified=False,
                               raw_odom_ready=False, fault='stale').items():
            cases.append(dict(state={key:value}))
        cases.append(dict(state=dict(driver_watchdog_state=dict(session='watchdog',monotonic_ns=9_750_000_000))))
        for change in cases:
            with self.subTest(change=change):
                w = StopWitness()
                before = observe(w,0)
                self.assertIsNone(observe(w,1,**change))
                observe(w,2)
                self.assertGreater(observe(w,3)['since'], before['since'])

    def test_no_fresh_endpoint_can_hide_expired_previous_source(self):
        w = StopWitness()
        self.assertIsNotNone(observe(w,0,sample=dict(source_stamp=109.78)))
        # The next source and receipt are both within 250 ms of their
        # predecessors, but the old source aged past 250 ms before receipt.
        self.assertIsNone(observe(w,1))

    def test_output_without_new_data_expires_at_source_deadline(self):
        w = StopWitness()
        first = observe(w,0)
        for i in range(1,5):
            self.assertEqual(w.output(inputs(i)[3]), first)
        self.assertIsNone(w.output(inputs(5)[3]))
        self.assertGreater(observe(w,6)['since'], first['since'])

    def test_reset_or_common_delay_breaks_history(self):
        w = StopWitness()
        first = observe(w,0)
        w.reset()
        self.assertGreater(observe(w,1)['since'], first['since'])
        self.assertIsNone(observe(w,8))


if __name__ == '__main__':
    unittest.main()
