"""Single downstream chassis command owner. Pure state machine; no ROS here."""
import math


class Arbiter:
    TIMEOUT = .25
    MODES = ('stop', 'navigation', 'manual', 'return')

    def __init__(self):
        self.return_speed=.05
        self.owner = None
        self.sequence = -1
        self.packet_at = None
        self.mode = 'stop'
        self.packet = None
        self.nav = None
        self.nav_at = None
        self.acquired_at = None
        self.fault = None
        self.odom_at = None
        self.still_since = None
        self.odom_stamp = None
        self.nav_active = None

    def fail(self, reason):
        self.fault = reason
        self.mode = 'stop'
        return (0., 0.)

    def odom(self, v, w, stamp, now, frame_ok=True):
        if (not frame_ok or not all(math.isfinite(x) for x in (v, w, stamp, now)) or
                (self.odom_stamp is not None and stamp <= self.odom_stamp)):
            self.fail('invalid/repeated odometry'); return
        if self.odom_at is None or not 0 <= now-self.odom_at <= self.TIMEOUT:
            self.still_since = None
        self.odom_stamp, self.odom_at = stamp, now
        if abs(v) <= .01 and abs(w) <= .02:
            if self.still_since is None: self.still_since = now
        else:
            self.still_since = None

    def quiet(self, now):
        return (self.odom_at is not None and 0 <= now-self.odom_at <= self.TIMEOUT and
                self.still_since is not None and now-self.still_since >= 2.)

    def receive(self, packet, now, ros_now):
        try:
            owner, seq, mode = packet['owner'], packet['sequence'], packet['mode']
            v, w = packet['v'], packet['w']
            if (not isinstance(owner, str) or not owner or type(seq) is not int or
                    mode not in self.MODES or not all(math.isfinite(x) for x in (v, w, packet['stamp'])) or
                    not 0 <= ros_now-packet['stamp'] <= self.TIMEOUT):
                raise ValueError('invalid/stale authority packet')
            if self.owner is not None and owner != self.owner:
                # New panels must explicitly request a stationary reset; never take over in motion.
                if not (mode == 'stop' and packet.get('reset') is True and self.quiet(now)):
                    raise ValueError('competing authority owner')
                self.sequence = -1
            if seq <= self.sequence: raise ValueError('replayed authority sequence')
            if 'station_limit_m_s' in packet:
                cap=packet['station_limit_m_s']
                if mode!='navigation' or type(cap) not in (int,float) or not 0<cap<=.25:
                    raise ValueError('invalid station speed limit')
            if self.mode==mode=='navigation' and ('station_limit_m_s' in packet)!=('station_limit_m_s' in self.packet):
                raise ValueError('navigation profile change requires stop')
            if packet.get('reset') is True:
                if mode != 'stop' or not self.quiet(now) or v != 0 or w != 0:
                    raise ValueError('reset requires fresh continuous standstill')
                self.fault = None
            if mode == 'return' and (v > 0 or abs(v) > self.return_speed or abs(w) > abs(v)/1.78+1e-9):
                raise ValueError('return command exceeds independent envelope')
            if mode == 'manual' and (abs(v) > .3 or abs(w) > abs(v)/1.78+1e-9):
                raise ValueError('manual command exceeds envelope')
            if mode != self.mode:
                if self.mode != 'stop' and mode != 'stop':
                    raise ValueError('control handoff must pass through stop')
                if mode == 'return' and (not self.quiet(now) or self.nav_active is not False):
                    raise ValueError('return handoff requires inactive navigation and standstill')
                self.acquired_at = now
                self.nav_at = None  # No buffered navigation command survives a handoff.
            self.owner, self.sequence = owner, seq
            self.packet_at, self.packet = now, dict(packet)
            if self.fault is None: self.mode = mode
        except (ValueError, KeyError, TypeError, OverflowError) as error:
            self.fail(str(error))

    def navigation(self, v, w, now):
        if self.mode=='return' and (abs(v)>.001 or abs(w)>.001):
            self.fail('navigation velocity during return');return
        if not all(math.isfinite(x) for x in (v, w, now)):
            self.fail('invalid navigation velocity'); return
        self.nav, self.nav_at = (v, w), now

    def tick(self, now, *, graph_ok=True):
        if not graph_ok: return self.fail('unexpected chassis command graph')
        if self.fault: return (0., 0.)
        if self.mode == 'stop': return (0., 0.)
        if self.packet_at is None or not 0 <= now-self.packet_at <= self.TIMEOUT:
            return self.fail('panel authority heartbeat expired')
        if self.odom_at is None or not 0 <= now-self.odom_at <= self.TIMEOUT:
            return self.fail('odometry feedback expired')
        if self.mode == 'return' and self.nav_active is not False:
            return self.fail('navigation reacquired control during return')
        if self.mode == 'navigation':
            if self.nav_at is None or self.nav_at < self.acquired_at:
                return (0., 0.)
            if not 0 <= now-self.nav_at <= self.TIMEOUT:
                return self.fail('navigation command expired')
            cap=self.packet.get('station_limit_m_s')
            if cap is not None:
                # Charge trips must be forward-only for reverse replay. Check after smoothing.
                v,w=self.nav
                if v<=0:return (0.,0.)
                if v>cap:
                    v,w=cap,w*(cap/v)
                return (v,max(-v/1.78,min(w,v/1.78)))
            return self.nav
        return self.packet['v'], self.packet['w']


class StopWitness:
    """Read-only evidence across status packets missed by a parked panel."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.lanes = {}
        self.since = None

    def _note(self, lane, identity, stamp, received, ros_now, sequence=None, relay=None):
        # Keep both clocks. A fresh arrival cannot hide a gap after the previous
        # source expired, even if consecutive source stamps are close together.
        limit = Arbiter.TIMEOUT
        old = self.lanes.get(lane)
        if (not all(math.isfinite(t) and t > 0 for t in (stamp, received, ros_now))
                or not 0 <= ros_now-stamp <= limit
                or (old and (identity != old['identity']
                             or not old['stamp'] < stamp <= old['stamp']+limit
                             or not old['at'] < received <= old['until']
                             or not old['ros'] < ros_now <= old['stamp']+limit
                             or (sequence is not None and sequence != old['seq']+1)
                             or (relay is not None and not old['relay'] < relay <= old['relay']+limit)))):
            self.reset()
            return False
        self.lanes[lane] = dict(identity=identity, stamp=stamp, at=received, ros=ros_now,
                                until=received+(limit-(ros_now-stamp)), seq=sequence, relay=relay)
        return True

    def raw(self, sample, envelope, ros_now):
        # RawTracker has already checked frame, publisher, finite pose and clocks.
        seq, relay = envelope.get('relay_sequence'), envelope.get('relay_received_ros')
        if (not sample or type(seq) is not int or seq < 1 or type(relay) not in (float,int)
                or not sample['source_stamp'] <= relay <= ros_now
                or not envelope.get('relay_instance') or any(sample['velocity'])):
            self.reset()
            return
        identity = (sample['source_key'], sample['raw_epoch'], envelope['relay_instance'],
                    sample['publisher_gid'], tuple(sample['pose']))
        self._note('raw', identity, sample['source_stamp'], sample['received_at'], ros_now, seq, relay)

    def odom(self, stamp, received, ros_now, valid, xy, quaternion, velocity):
        if (not valid or any(velocity) or not all(math.isfinite(v) for v in (*xy, *quaternion))
                or abs(sum(v*v for v in quaternion)-1.) > .02):
            self.reset()
            return
        x,y,z,w = quaternion
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        self._note('odom', (*xy, yaw), stamp, received, ros_now)

    def output(self, state):
        # Observe the final command after arbitration, watchdog and limiter.
        now, ros = state['output_monotonic_s'], state['output_ros_stamp']
        watchdog = state['driver_watchdog_state'] or {}
        identity = (state['owner'], state['instance_id'], state['raw_source_key'], state['raw_epoch'],
                    (state['driver_identity'] or {}).get('sink_gid'), watchdog.get('session'))
        if (not all(identity) or state['mode'] != 'stop' or state['fault'] is not None
                or state['output_v_m_s'] != 0. or state['output_w_rad_s'] != 0.
                or state['driver_reset_pending'] is not False or state['raw_odom_error'] is not None
                or not 0 <= now-watchdog['monotonic_ns']/1e9 <= Arbiter.TIMEOUT
                or not all(state[k] is True for k in ('commissioned','graph_ready','driver_gate_verified',
                                                     'driver_watchdog_ready','raw_odom_ready'))):
            self.reset()
            return None
        if not self._note('output', identity, ros, now, ros, state['output_sequence']):
            return None
        if len(self.lanes) != 3:
            return None
        raw, odom = self.lanes['raw'], self.lanes['odom']
        if (raw['identity'][:2] != identity[2:4] or raw['identity'][-1] != odom['identity']
                or any(not lane['at'] <= now <= lane['until'] or
                       not lane['ros'] <= ros <= lane['stamp']+Arbiter.TIMEOUT for lane in (raw,odom))):
            self.reset()
            return None
        if self.since is None:
            self.since = now
        return dict(since=self.since, source_stamp=raw['stamp'], relay_sequence=raw['seq'])
