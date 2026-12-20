"""Charging pre-dock profile. No publishers, correction moves or arm permissions."""
import math


def speed_limit(state):
    """Cap the existing Nav2 command, from 25 cm/s at 85 cm to 9 cm/s at 25 cm."""
    pose=state.get('pose')
    target=state.get('goal_target')
    if not pose or not target or not 0<=state['pose_age']<=1. or not all(map(math.isfinite,(*pose,*target))):
        return 0.
    remaining=math.dist(pose[:2],target[:2])
    return .09+.16*min(1.,max(0.,(remaining-.25)/.60))


def errors(pose,target):
    dx,dy=pose[0]-target[0],pose[1]-target[1]
    c,s=math.cos(target[2]),math.sin(target[2])
    yaw=pose[2]-target[2]
    return dict(distance_m=math.hypot(dx,dy),forward_m=c*dx+s*dy,left_m=-s*dx+c*dy,
                yaw_deg=math.degrees(math.atan2(math.sin(yaw),math.cos(yaw))))


class ParkingCheck:
    """Freeze map-frame observations at arrival. Raw odometry remains the return reference."""
    def __init__(self,target,state):
        self.target=tuple(target)
        self.epoch=state['localization_epoch']
        self.grid=state.get('map_grid_sha')
        self.trace=[]
        self.report=None

    def observe(self,state,session,map_sha,now):
        if self.report is not None:return
        pose=state.get('pose')
        same=(map_sha==session.map_sha==state.get('map_sha256') and
              self.epoch==state.get('localization_epoch') and
              self.grid and self.grid==state.get('map_grid_sha') and
              state.get('navigation_id')==session.goal_id)
        fresh=(pose and all(map(math.isfinite,pose)) and
               all(0<=state.get(k,math.inf)<=.5 for k in ('pose_age','alignment_age','scan_age')))
        if same and fresh and (not self.trace or now-self.trace[-1]['at']>=.18 or
                               session.phase=='outbound_stopped'):
            a=state['arbiter']
            self.trace.append(dict(at=now,pose_stamp=state['pose_stamp'],pose=pose,
                                   path_end=state['path'][-1] if state.get('path') else None,
                                   path_end_yaw=state.get('path_end_yaw'),path_reverse_m=state.get('path_reverse_m'),
                                   nav_input=a.get('nav_input'),limit_m_s=a.get('station_limit_m_s'),
                                   nav_status=state['goal_status'],speed=state['raw_odom']['velocity'][0],
                                   output_v=a.get('output_v_m_s'),output_w=a.get('output_w_rad_s')))
        if session.phase!='outbound_stopped':return
        self.report=dict(target=self.target,frame='map',goal_id=session.goal_id,
                         map_sha256=session.map_sha,finished_at=session.arrived_at,
                         limit_m=.10,limit_deg=6.,state='unknown')
        if not same or not fresh:
            self.report['reason']='地图或定位会话变化' if not same else '停车时定位或雷达不新鲜'
            return
        e=errors(pose,self.target)
        ok=e['distance_m']<=self.report['limit_m'] and abs(e['yaw_deg'])<=self.report['limit_deg']
        self.report.update(e,pose=pose,pose_stamp=state['pose_stamp'],pose_age=state['pose_age'],
                           state='within' if ok else 'outside')

    def summary(self):
        r=self.report
        if r['state']=='unknown':return '本轮停车待核对 · '+r['reason']
        result='达标' if r['state']=='within' else '超差'
        return '本轮停车{} · {:.1f} cm / {:.1f}°'.format(result,r['distance_m']*100,abs(r['yaw_deg']))

    def details(self):
        r=self.report
        if r['state']=='unknown':return self.summary()
        return ('相对预停靠位（地图定位）\n{} {:.1f} cm · {} {:.1f} cm · 车头{} {:.1f}°\n'
                '停车参考 ≤10 cm、≤6°，仍需现场核对。').format(
                '超前' if r['forward_m']>=0 else '未到',abs(r['forward_m'])*100,
                '偏左' if r['left_m']>=0 else '偏右',abs(r['left_m'])*100,
                '偏左' if r['yaw_deg']>=0 else '偏右',abs(r['yaw_deg']))
