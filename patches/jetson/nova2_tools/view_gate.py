"""Session, image and fresh observation checks for a single supervised view trial."""
import json
import math
from pathlib import Path
from statistics import median
import time
from collections import deque
import numpy as np

from observe import summarize, center_view


class ViewProgress:
    """Locate real joint feedback on the planned line, in receiver clock time."""
    def __init__(self,plan,metrics):
        pts=plan['points']
        self.q=np.degrees([p['positions'] for p in pts])
        self.limits=np.asarray(plan['joint_change_limit_deg'])
        self.edge=np.diff(self.q,axis=0)
        self.length=plan['distance_mm']
        self.history=deque(maxlen=256)
        self.last_progress=None
        self.high=0.
        self.metrics=metrics
        metrics.update(samples=0,max_error_deg=0.,travel_mm=0.)

    def update(self,stamp,q):
        if self.history and stamp==self.history[-1][0]:
            return
        q=np.array(q,float)
        if not np.isfinite(q).all() or np.any(abs(q-self.q[0])>self.limits):
            raise RuntimeError('实际反馈超出本轮关节变化范围')
        if not self.history and max(abs(q-self.q[0]))>.1:
            raise RuntimeError('首次关节反馈偏离观察起点')
        diff=q-self.q[:-1]
        t=np.clip(np.sum(diff*self.edge,axis=1)/np.sum(self.edge**2,axis=1),0.,1.)
        err=abs(diff-t[:,None]*self.edge).max(axis=1)
        i=int(np.argmin(err))
        mm=float((i+t[i])*self.length/len(t))
        if err[i]>.5 or mm<self.high-2.:
            raise RuntimeError('实际关节偏离观察路径或出现反向变化')
        if self.history:
            dt=stamp-self.history[-1][0]
            if not 0<dt<=.4 or mm-self.history[-1][1]>10*dt+2:
                raise RuntimeError('观察反馈不连续或进度跳变')
        if self.last_progress is None or mm>=self.last_progress[1]+1.:
            self.last_progress=(stamp,mm)
        if stamp-self.last_progress[0]>1.4 and self.length-mm>2:
            raise RuntimeError('观察位移未持续推进')
        self.high=max(mm,self.high)
        self.history.append((stamp,mm))
        self.metrics.update(samples=self.metrics['samples']+1,travel_mm=mm,
                            max_error_deg=max(float(err[i]),self.metrics['max_error_deg']))

    def fraction(self,at):
        if not self.history:
            return 0.
        stamp,mm=min(self.history,key=lambda item:abs(item[0]-at))
        if at<self.history[0][0] and self.high<2:
            return 0.
        if abs(stamp-at)>.25:
            raise RuntimeError('图像与关节反馈时间不匹配')
        return mm/self.length


class ViewGate:
    def __init__(self, path, invocation):
        self.path = Path(path)
        self.invocation = invocation
        self.pid = None
        self.last = None
        self.reference = None
        self.axis = None
        self.last_evidence = None
        self.progress = None

    def read(self):
        packet = json.loads(self.path.read_text())
        if packet['invocation'] != self.invocation or (self.pid and self.pid != packet['pid']):
            raise RuntimeError('相机进程或观察任务已变更')
        self.pid = packet['pid']
        rows = packet['frames']
        last = rows[-1]
        if not 0 <= time.monotonic()-last['at'] <= .4:
            raise RuntimeError('相机画面过期')
        if self.last is not None:
            if last['at'] < self.last['at']:
                raise RuntimeError('相机时间倒退')
            if last['at'] == self.last['at']:
                return rows
            if (last['at']-self.last['at'] > .4 or
                    any(b <= a for a,b in zip(self.last['number'], last['number']))):
                raise RuntimeError('画面中断或帧号未前进')
        if self.reference:
            # A status updated twice between polls must not hide an unsafe frame.
            for r in rows:
                if self.last is None or r['at'] > self.last['at']:
                    if self.moving and self.axis=='center':
                        check_center_image(r,self.reference,self.progress.fraction(r['at']))
                    else:
                        check_image(r, self.reference, self.axis if self.moving else None)
                    if r['coarse'] is not None or r['full'] is not None:
                        self.last_evidence = r['at']
                    elif r['at']-self.last_evidence > .30:
                        raise RuntimeError('连续缺少充电口轮廓或完整位姿证据')
        self.last = last
        return rows

    def bind(self, reference):
        self.reference = reference
        self.axis = reference['axis']
        self.moving = False
        self.last_evidence = self.last['at']

    def decision(self, since):
        rows = self.read()
        return summarize([r for r in rows if r['at'] > since])

    def confirm(self, since):
        new = center_view(self.decision(since))
        if (not new or new.get('axis')!=self.axis or
                new['distance_mm'] != self.reference['distance_mm']):
            raise RuntimeError('当前帧没有通过原距离的复核，禁止沿用旧建议')
        if self.axis=='center' and (math.dist(self.reference['vector_mm'],new['vector_mm'])>2 or
                abs(new['z_mm']-self.reference['z_mm'])>3):
            raise RuntimeError('居中向量或目标深度已改变，请重新观察')
        return new

    def visual_change(self, since, before):
        """Independent image check. It cannot authorize another movement."""
        rows = [r for r in self.read() if r['at'] > since]
        valid = []
        for r in reversed(rows):
            if (not r['clear'] or len(r['bbox']) != 4 or r['z_watch'] is None or
                    (r['coarse'] is None and r['full'] is None)):
                break
            valid.append(r)
            if len(valid) >= 6 and valid[0]['at']-r['at'] >= .7:
                break
        if len(valid) < 6 or valid[0]['at']-valid[-1]['at'] < .7:
            return dict(verified=False, reason='停稳后连续证据不足')
        z = [r['z_watch'] for r in valid]
        centers = [r['bbox'][0]+r['bbox'][2]/2 for r in valid]
        old = before['bbox']
        dx = median(centers) - (old[0]+old[2]/2)
        dz = before['z_mm']-median(z)
        stable = max(z)-min(z) <= 4 and max(centers)-min(centers) <= 6
        if before['axis']=='center':
            fx,fy,u0,v0=before['optics']
            mouths=[]
            for row in valid:
                if row['full'] is not None:
                    x,y,depth=np.asarray(row['full'])[:3,3]
                    mouths.append((u0+fx*x/depth,v0+fy*y/depth))
                else:
                    mouths.append((row['coarse']['cx'],row['coarse']['cy']))
            off=np.median(mouths,axis=0)-[u0,v0]
            return dict(verified=bool(stable and abs(dz-50)<=9 and np.linalg.norm(off)<=10),
                        depth_gain_mm=dz,image_shift_px=dx,center_error_px=off.tolist())
        if before['axis'] == 'forward':
            expected = abs(dz-before['distance_mm']) <= 5 and abs(dx) <= 14
        else:
            shift = 607*before['distance_mm']/before['z_mm']
            expected = abs(dx-(shift if before['axis']=='left' else -shift)) <= 7 and abs(dz) <= 5
        return dict(verified=bool(stable and expected), depth_gain_mm=dz, image_shift_px=dx)


def check_center_image(row,ref,t):
    """Project the original plate and lip along the measured fixed-orientation path."""
    if (not row['clear'] or len(row['bbox'])!=4 or row['z_watch'] is None or
            row['reason'] not in ('missing_signed_d_profile','selected')):
        raise RuntimeError('居中期间目标或邻域深度证据中断')
    fx,fy,u0,v0=ref['optics']
    dx,dy,dz=[v*t for v in ref['vector_mm']]
    z=ref['z_mm']
    def project(u,v,depth):
        return (u0+((u-u0)*depth-fx*dx)/(depth-dz),
                v0+((v-v0)*depth-fy*dy)/(depth-dz))
    a,b,w,h=ref['bbox']
    x,y,r,s=row['bbox']
    expected=project(a+w/2,b+h/2,z)
    scale=z/(z-dz)
    if (abs(row['z_watch']-(z-dz))>9 or math.dist((x+r/2,y+s/2),expected)>14 or
            abs(r/(w*scale)-1)>.08 or abs(s/(h*scale)-1)>.08):
        raise RuntimeError('实际外框或深度偏离居中路径')
    predicted=project(ref['cx'],ref['cy'],ref['lip_depth_mm'])
    coarse=row['coarse']
    if row['full'] is not None:
        x,y,depth=np.asarray(row['full'])[:3,3]*1000.
        if (not depth>0 or abs(depth-(ref['lip_depth_mm']-dz))>9 or
                math.dist((u0+fx*x/depth,v0+fy*y/depth),predicted)>12):
            raise RuntimeError('完整位姿与预期口心不符')
    elif coarse is not None:
        if (abs(coarse['z_mm']-(z-dz))>5 or math.dist((coarse['cx'],coarse['cy']),predicted)>12 or
                any(abs(coarse[k]-ref[k])>4 for k in ('tilt_x','tilt_y'))):
            raise RuntimeError('实测口心或角度偏离居中路径')


def check_image(row, ref, axis):
    moving = axis is not None
    if (not row['clear'] or len(row['bbox']) != 4 or
            (ref['axis']=='center' and (row.get('nearest_mm') or 0)<300) or
            row['reason'] not in ('missing_signed_d_profile', 'selected')):
        raise RuntimeError('目标、深度或画面近处有变化')
    x,y,w,h = row['bbox']
    a,b,u,v = ref['bbox']
    # A short axial move slightly enlarges an offset image, but should not
    # create a new contour or translate the mount across the frame.
    # A horizontal camera translation shifts the image in the opposite direction.
    shift = {'left': 12, 'right': -12}.get(axis, 0)
    ax = x+w/2-a-u/2
    delta_z = (row['z_watch'] or 0)-ref['z_mm']
    travel = ref['distance_mm'] if axis == 'forward' else 0
    if not -travel-9 <= delta_z <= 9:
        raise RuntimeError('目标邻域测距已变化')
    limit = (abs(shift)+8 if shift else 14) if moving else 6
    if (abs(ax-shift) > limit or abs(y+h/2-b-v/2) > (14 if moving else 6) or
            not (.94 <= w/u <= (1.15 if moving else 1.06)
                 and .94 <= h/v <= (1.15 if moving else 1.06))):
        raise RuntimeError('充电口轮廓已变动，取消本次观察')
    d = row['coarse']
    if not moving and row['full'] is not None:
        raise RuntimeError('画面已恢复完整位姿，无需继续靠近')
    if d is not None:
        for key, tolerance in [('z_mm',4), ('cx',5), ('cy',5), ('tilt_x',4), ('tilt_y',4)]:
            delta = d[key]-ref[key]
            if moving:
                if key == 'z_mm':
                    if not -travel-5 <= delta <= 5:
                        raise RuntimeError('观察中的目标深度异常')
                    continue
                if key in ('cx','cy'):
                    tolerance = 15 if key == "cy" or not shift else 32
            if not math.isfinite(delta) or abs(delta)>tolerance:
                raise RuntimeError('目标位置或姿态改变，请重新观察')
    elif (not moving and row['reason'] != 'missing_signed_d_profile' and
          not (row['reason']=='selected' and row.get('pending') is True)):
        raise RuntimeError('当前目标证据中断')
