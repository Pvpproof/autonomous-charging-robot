"""Bounded, one-shot localization on stationary base-frame scans. No ROS writes."""
import math
import numpy as np
import yaml
from pathlib import Path

def context(s):
    """A preview belongs to one stopped interval, map, driver and AMCL session."""
    a=s.get('arbiter',{})
    if not s.get('initial_ready') or s.get('grid') is None or not s.get('map_grid_sha'):
        raise ValueError('请先启动本图定位，等待地图和定位服务')
    if any(s.get(k) for k in ('busy','manual','manual_stop_pending','return_active','docking_hold','stop_reset_pending')):
        raise ValueError('请先结束操控和底盘任务，保持停车')
    if not (0<=s.get('scan_age',math.inf)<=.5 and 0<=s.get('scan_source_age',math.inf)<=.5):
        raise ValueError('等待最新雷达数据')
    if not (0<=s.get('odom_age',math.inf)<=.25 and s.get('odom_frame_valid') and s.get('stationary_samples',0)>=3 and
            s.get('reset_still_s',0)>=2 and s.get('stationary_since') is not None):
        raise ValueError('等待里程计连续确认停稳 2 秒')
    if not (0<=s.get('arbiter_age',math.inf)<=.25 and a.get('mode')=='stop' and
            a.get('instance_id') and a.get('output_v_m_s')==a.get('output_w_rad_s')==0):
        raise ValueError('等待底盘控制器确认零速')
    return (s['stationary_since'],s['grid_seq'],s['map_grid_sha'],s['localization_epoch'],
            a['instance_id'],a.get('raw_epoch'),s.get('software_stop'),a.get('fault'),s.get('map_sha256'))

def scan_batch(scans,now):
    if len(scans)<5:raise ValueError('等待连续雷达帧，请稍后再试')
    frames=scans[-5::2]
    stamps=[m.header.stamp.sec+m.header.stamp.nanosec/1e9 for m in frames]
    if not (0<=now-stamps[-1]<=.5 and now-stamps[0]<=.9 and
            stamps[0]<stamps[1]<stamps[2] and len({m.header.frame_id for m in frames})==1):
        raise ValueError('雷达帧时间异常或不连续，请稍后重试')
    return frames

def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])

def scan_in_base(scan,laser):
    r=np.asarray(scan.ranges,dtype=float)
    ok=np.isfinite(r)&(r>=max(.12,scan.range_min))&(r<=min(8.,scan.range_max))
    a=scan.angle_min+np.flatnonzero(ok)*scan.angle_increment
    if len(a)<100 or len(np.unique(np.floor((a%(2*math.pi))/(math.pi/6))))<5:
        raise ValueError('雷达有效范围不足，请检查遮挡后重试')
    return np.column_stack((r[ok]*np.cos(a),r[ok]*np.sin(a)))@rotation(laser[2]).T+laser[:2]

def map_masks(doc,grid):
    from charging_robot.shared.model import yaw_of
    h,w=doc.height,doc.width
    info=grid.info;o=info.origin
    meta=yaml.safe_load(Path(doc.yaml_path).read_bytes())
    if (meta.get('mode','trinary')!='trinary' or grid.header.frame_id!='map' or
            (info.height,info.width)!=(h,w) or abs(info.resolution-doc.resolution)>1e-6 or
            not np.allclose(doc.origin,(o.position.x,o.position.y,yaw_of(o.orientation)),rtol=0,atol=1.e-5)):
        raise ValueError('请核对定位服务与面板使用同一张三值地图')
    gray=doc.rgb[::-1].mean(axis=2)
    prob=gray/255 if meta.get('negate',0) else 1-gray/255
    walls=prob>meta['occupied_thresh']
    if not np.array_equal(walls,np.asarray(grid.data).reshape(h,w)==100):
        raise ValueError('雷达地图与面板障碍图不一致，请重新加载地图')
    # Retain unknown cells in the saved PGM even if a loader has treated them as free.
    free=(prob<meta['free_thresh'])&(gray!=205)&(np.asarray(grid.data).reshape(h,w)==0)
    return walls,free

def footprint_clear(free,pose,res):
    # Coordinates in the map grid frame, meters. Include the deployed 1 cm padding.
    rot=rotation(pose[2]);center=pose[:2]+rot[:,0]*.26
    half=np.array([.42,.39])
    ext=np.abs(rot)@half
    left,bottom=np.floor((center-ext)/res).astype(int)
    right,top=np.ceil((center+ext)/res).astype(int)
    if left<0 or bottom<0 or top>free.shape[0] or right>free.shape[1]:return False
    iy,ix=np.nonzero(~free[bottom:top,left:right])
    cells=(np.column_stack((ix+left,iy+bottom))+.5)*res
    return not np.any(np.all(np.abs((cells-center)@rot)<=half+.5*res*np.abs(rot[:,0]).sum(),axis=1))

def coarse_search(walls,seed,points,res):
    from scipy.ndimage import distance_transform_edt
    if not .02<=res<=.10:raise ValueError('辅助定位适用于每格 2 至 10 厘米的地图')
    # Score an XY window for each rotation, using one clipped likelihood field.
    radius=math.ceil(.60/res)
    step=max(1,round(.05/res))
    offsets=np.arange(-(radius//step)*step,radius+1,step)
    field=distance_transform_edt(~walls).astype(np.float32)*res
    field=np.exp(-.5*(field/.075)**2)
    field=np.pad(field,radius+1)
    h,w=field.shape
    ii=(offsets[:,None]*w+offsets).ravel()
    angles=seed[2]+np.deg2rad(np.arange(-16,17,2))
    sample=points[::max(1,len(points)//160)]
    scores=[]
    for a in angles:
        pix=np.floor((sample@rotation(a).T+seed[:2])/res).astype(int)+radius+1
        x,y=pix.T
        inside=(x>=radius)&(x<w-radius)&(y>=radius)&(y<h-radius)
        base=(x[inside]+y[inside]*w)
        scores.append(field.ravel()[base[:,None]+ii].sum(0)/len(sample))
    scores=np.asarray(scores).reshape(len(angles),len(offsets),len(offsets))
    k,j,i=np.unravel_index(np.argmax(scores),scores.shape)
    best=scores[k,j,i]
    if best<.50:raise ValueError('雷达与地图重合不足，请重新粗点位置和朝向')
    if k in (0,len(angles)-1) or max(abs(offsets[i]),abs(offsets[j]))>=offsets[-1]:
        raise ValueError('匹配点接近搜索边缘，请把起点标得更近一些')
    far=(np.hypot(offsets[None,:]-offsets[i],offsets[:,None]-offsets[j])*res>.22)
    other=far[None,:,:]|(np.abs(angles-angles[k])[:,None,None]>=math.radians(7))
    if best-scores[other].max()<.07:
        raise ValueError('附近有多个相似位置，请核对地标并重新标记')
    return np.array([seed[0]+offsets[i]*res,seed[1]+offsets[j]*res,angles[k]])

def refine(tree,pose,points):
    # Robust planar point-to-point registration; full scan, no motion model.
    for _ in range(24):
        xy=points@rotation(pose[2]).T+pose[:2]
        dist,idx=tree.query(xy)
        valid=dist<.14
        if valid.sum()<.55*len(points):raise ValueError('可匹配的雷达点不足，请重新标记')
        q=xy[valid];r=tree.data[idx[valid]]
        w=1/(1+(dist[valid]/.05)**2);w/=w.sum()
        u=w@q;v=w@r
        a=q-u;b=r-v
        yaw=math.atan2(w@(a[:,0]*b[:,1]-a[:,1]*b[:,0]),w@(a*b).sum(1))
        delta=(pose[:2]-u)@rotation(yaw).T+v-pose[:2]
        pose=pose+np.array([*delta,yaw])
        if np.linalg.norm(delta)<.0005 and abs(yaw)<.0002:break
    return pose

def match(doc,grid,scans,seed):
    from scipy.spatial import cKDTree
    walls,free=map_masks(doc,grid)
    if not walls.any():raise ValueError('地图中没有可匹配的障碍')
    res=doc.resolution
    clouds=[scan_in_base(*s) for s in scans]
    origin=np.asarray(doc.origin)
    rough=np.asarray(seed)-origin
    rough[:2]=rough[:2]@rotation(origin[2])
    tree=cKDTree((np.argwhere(walls)[:,::-1]+.5)*res)
    coarse=coarse_search(walls,rough,clouds[0],res)
    fit=refine(tree,coarse,clouds[0])
    if np.linalg.norm(fit[:2]-rough[:2])>.60 or abs(fit[2]-rough[2])>math.radians(16):
        raise ValueError('修正幅度过大，请重新标记')
    if not footprint_clear(free,fit,res):
        raise ValueError('建议位置的车身覆盖障碍或未知区域，请现场核对')
    def errors(p,cloud):return tree.query(cloud@rotation(p[2]).T+p[:2])[0]
    # The other two frames were held out of search and refinement.
    for cloud in clouds[1:]:
        dist=errors(fit,cloud)
        if np.median(dist)>max(.055,res*.75) or np.mean(dist<=.10)<.70:
            raise ValueError('多帧雷达未能确认同一位置，请检查地标和遮挡')
    before=float(np.median(errors(rough,clouds[-1])))
    after=float(np.median(dist))
    if after>before+.01:raise ValueError('修正后偏差增大，不建议应用')
    xy=fit[:2]@rotation(origin[2]).T+origin[:2]
    yaw=math.remainder(float(fit[2]+origin[2]),2*math.pi)
    pose=(float(xy[0]),float(xy[1]),yaw)
    preview=clouds[-1][::2]@rotation(yaw).T+xy
    return dict(pose=pose,scan=preview.tolist(),before=before,after=after)
