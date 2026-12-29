"""Read-only evidence from the one active camera. Never supplies a robot target."""
from collections import deque
import json
import os
from pathlib import Path
import re
import tempfile
import cv2
import numpy as np
from .view_evidence import measure


class ViewFeed:
    def __init__(self, invocation, folder, profile):
        expected = os.environ.get('CHARGING_CAMERA_SERIAL', '').strip()
        if not expected:
            raise RuntimeError('请先配置手眼标定对应的 CHARGING_CAMERA_SERIAL')
        if (not re.fullmatch('[a-f0-9]{32}', invocation) or
                profile.get_device().get_info(__import__('pyrealsense2').camera_info.serial_number) != expected):
            raise RuntimeError('观察任务或手眼相机身份不符')
        self.invocation = invocation
        self.scan = os.environ.get('CHARGE_VIEW_FIXED_SCAN') == '1'
        self.panel_test = self.scan and os.environ.get('CHARGE_VIEW_SCAN_MODE') == '--for-test'
        self.path = Path(folder) / 'view_observation.json'
        self.mode_path = self.path.with_name('view_mode.json')
        self.phase = 0
        self.recent = deque(maxlen=24)
        self.last = None
        self.pair_at = None

    def _depth(self, depth, intrinsics, exposure, ids):
        if (abs(intrinsics['cx']-324)>2 or abs(intrinsics['cy']-246)>2
                or abs(intrinsics['fx']-607)>2 or abs(intrinsics['fy']-606)>2
                or depth.shape != (480,640)):
            raise RuntimeError('观察相机内参或分辨率改变')
        # A nearer return or extensive missing depth vetoes approach. No
        # inference of free space below the field of view is made here.
        valid = depth > 0
        fraction = valid.mean()
        # Same full-frame nonzero minimum as before. Save its location too,
        # including the frame that vetoes a move. Never crop the safety check.
        minimum,_,pixel,_ = cv2.minMaxLoc(depth, mask=valid.view(np.uint8))
        floor = .245
        if self.scan:
            floor = .150 if self.phase in (1,2) else .200
        clear = fraction >= .85 and minimum >= floor/intrinsics['scale']
        nearest = minimum*intrinsics['scale']*1000 if clear else None
        row = dict(at=exposure, number=ids, clear=bool(clear), nearest_mm=nearest,
                   optics=[float(intrinsics[k]) for k in ('fx','fy','cx','cy')])
        if self.scan:
            row['near_px'] = pixel if fraction else None
            region = valid[96:384,128:512]
            center = region.mean()
            tiles = region.reshape(3,96,3,128).mean(axis=(1,3))
            tile = tiles.min()
            covered = center >= .75 and tile >= .40
            if not clear or not covered:
                row['depth_fractions'] = [float(fraction),float(center),float(tile)]
                i, j = divmod(int(tiles.argmin()), 3)
                row['worst_tile_rc'] = [i+1, j+1]
                if not clear and fraction:
                    row['min_return_mm'] = minimum*intrinsics['scale']*1000
            row.update(scan=True, coverage=bool(covered), phase=self.phase, pair_at=self.pair_at, processed=False,
                       full=None, coarse=None, pending=False, reason='depth_only')
        return row

    def begin_frame(self, depth, intrinsics, exposure, color_frame, depth_frame):
        # Track both sources, even when a frameset cannot be used for ICP.
        ids = (color_frame.get_frame_number(), depth_frame.get_frame_number())
        previous = self.last
        if previous and (ids[0] < previous[0] or ids[1] < previous[1]):
            raise RuntimeError(f'相机帧号倒退，彩色/深度 {previous} -> {ids}')
        self.last = ids
        if previous and (ids[0] == previous[0] or ids[1] == previous[1]):
            print(f'[扫描相机] 阶段 {self.phase} 彩色/深度 {previous} -> {ids}，'
                  + ('深度重复，跳过' if ids[1] == previous[1] else '彩色重复，仅检查新深度'), flush=True)
            if ids[1] != previous[1]:
                self.recent.append(self._depth(depth,intrinsics,exposure,ids))
                self._publish()
            return False
        # Even phases are stationary. An old command cannot start or resume ICP.
        if self.mode_path.exists():
            mode = json.loads(self.mode_path.read_text())
            if mode['invocation'] == self.invocation:
                phase = mode['phase']
                if (mode['pid'] != os.getpid() or type(phase) is not int or
                        not self.phase <= phase <= min(2, self.phase+1)):
                    raise RuntimeError('扫描相机阶段异常')
                self.phase = phase
            elif self.phase:
                raise RuntimeError('扫描任务已变化')
        elif self.phase:
            raise RuntimeError('扫描阶段凭证丢失')
        self.pair_at = exposure
        self.recent.append(self._depth(depth,intrinsics,exposure,ids))
        self._publish()
        return True

    def write(self, color, depth, intrinsics, diag, exposure, color_frame, depth_frame, locked, measurement=None):
        if self.scan:
            # Commit the result to its original depth sample, never refresh its acquisition time.
            row = self.recent[-1]
            if self.phase % 2 or row['at'] != exposure or self.pair_at != exposure or row['processed']:
                raise RuntimeError('ICP 结果与当前停点帧不一致')
            if self.phase == 0:
                from .scan_hint import contact_hint, mouth_hint
                row['mouth'] = mouth_hint(color, diag, row)
                if (self.panel_test and row['mouth'] is None and row['clear'] and row['coverage']
                        and row['dark_regions'] <= 1 and diag.get('segmentation_reason') not in
                        ('ambiguous_visual_regions','ambiguous_depth_regions')):
                    hint = contact_hint(color, depth, intrinsics)
                    if hint is not None:
                        row['contacts'] = hint
            row.update(processed=True, pending=diag.get('status')=='candidate: pending_confirmation',
                       reason=diag.get('segmentation_reason'),
                       full=np.asarray(diag['display_T']).tolist() if locked else None)
            if self.phase == 2 and diag.get('segmentation_method') == 'frame_edges_merged' and self.panel_test:
                box = diag.get('bbox_xywh')
                if box and box[2] > 0 and box[3] > 0:
                    row['rim_box'] = box
            if self.phase == 2 and not locked and self.panel_test:
                # This flag permits a short gap between real observations. It
                # never supplies a pose or overrides the full-frame depth veto.
                projected = diag.get('profile_trace', {}).get('projected_reason')
                status = diag.get('status')
                # Curvature rejections never supply a pose. A pending fit can
                # contradict a group, but it cannot vote for one or be planned.
                if ('rim_box' in row and row['pending'] and row['reason'] == 'selected'
                        and diag.get('diagnostics_deferred_for_confirmation')
                        and diag.get('filtered_cloud_pose_source') == 'UNCONFIRMED_candidate'
                        and diag['quality'].get('valid') and diag.get('registration_T') is not None):
                    row['pending_check'] = np.asarray(diag['registration_T']).tolist()
                if 'rim_box' in row and (row['reason'], status, projected) in (
                        ('inverted_mouth_curvature', 'invalid: no_contour_or_insufficient_raw_depth', None),
                        ('selected', 'invalid: icp_reprojection_inverted_mouth_curvature', 'd_profile_and_recess')):
                    row['rim_gap'] = True
                row['depth_gap'] = (
                    status == 'invalid: no_contour_or_insufficient_raw_depth' and
                    (row['reason'], projected) in (
                        ('missing_plate_plane', 'missing_depth_region'),
                        ('missing_plate_plane', 'missing_plate_plane'),
                        ('insufficient_mouth_depth', 'insufficient_mouth_depth'))
                    or row['reason'] == 'selected' and
                    status == 'invalid: icp_reprojection_insufficient_mouth_depth')
            # The ring already contains the trusted matrix. Keep only this frame's
            # acquisition stamp and scores for the pre-alignment handoff.
            row['acquisition_time'] = diag.get('acquisition_time')
            if locked and measurement is not None:
                if (measurement['measurement_time'] != row['acquisition_time'] or
                        not measurement['pose_valid'] or not measurement['pose_fresh'] or
                        measurement['quality_level'] != 'full_geometry' or measurement['planning_ready']):
                    row.update(full=None, reason='stale_or_inconsistent_measurement')
                else:
                    row.update(fitness=measurement['fitness'], rmse_m=measurement['rmse_m'])
            self._publish()
            return
        ids = (color_frame.get_frame_number(), depth_frame.get_frame_number())
        if self.last and any(n <= p for n, p in zip(ids, self.last)):
            raise RuntimeError('相机帧号未前进')
        self.last = ids
        row = self._depth(depth,intrinsics,exposure,ids)
        # Keep a range check even as the rim becomes visible and coarse
        # measurements give way to real ICP. Missing data is never clearance.
        box = diag.get('bbox_xywh')
        z = None
        if box:
            x,y,w,h = map(int,box)
            roi = depth[y:y+h:2,x:x+w:2]
            if roi.size and np.count_nonzero(roi) >= .65*roi.size:
                z = float(np.median(roi[roi>0])*intrinsics['scale']*1000)
        row.update(z_watch=z,
                   pending=diag.get('status')=='candidate: pending_confirmation',
                   bbox=list(map(int,diag.get('bbox_xywh') or [])), reason=diag.get('segmentation_reason'),
                   full=np.asarray(diag['display_T']).tolist() if locked else None,
                   coarse=measure(color, depth, intrinsics, diag) if row['clear'] and not locked else None)
        self.recent.append(row)
        self._publish()

    def _publish(self):
        tmp = self.path.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(invocation=self.invocation, pid=os.getpid(),
                                      frames=list(self.recent)), allow_nan=False))
        tmp.replace(self.path)


class NearHistory:
    """Only store crops from a matching, aborted approach. No motion decisions."""
    def __init__(self):
        self.live = deque(maxlen=5)
        self.crops = deque(maxlen=120)

    def add(self, row, depth, color):
        # The camera loop already owns a BGR copy. Z16 borrows a sensor buffer.
        self.live.append((row, depth.copy(), color))
        if len(self.live) >= 3:
            self._crop(len(self.live)-3)

    def _crop(self, index):
        row, depth, _ = self.live[index]
        if not row['near_px']:
            return
        x,y = row['near_px']
        h,w = depth.shape
        x0,y0 = min(max(0,x-24),w-49),min(max(0,y-24),h-49)
        region = np.s_[y0:y0+49,x0:x0+49]
        window = list(self.live)[max(0,index-2):index+3]
        self.crops.append((row, (x0,y0), [r for r,_,_ in window],
                           np.stack([z[region] for _,z,_ in window]),
                           np.stack([bgr[region] for _,_,bgr in window])))

    def save(self, folder, invocation, scale):
        path = folder.parent/'realtime_runs'/('view-trial-'+invocation+'.json')
        if not self.live or not path.is_file():
            return
        report = json.loads(path.read_text())
        veto = report.get('depth_veto')
        if (not veto or report['invocation'] != invocation or veto['pid'] != os.getpid()
                or veto['phase'] != 1 or veto['nearest_mm'] >= veto['required_mm']):
            return
        # An immediate exit can leave zero or one later depth frames.
        for i in range(max(0,len(self.live)-2),len(self.live)):
            self._crop(i)
        for row, origin, rows, depths, colors in reversed(self.crops):
            if (row['at'] != veto['at'] or list(row['number']) != veto['number']
                    or list(row['near_px']) != veto['near_px']
                    or row.get('min_return_mm',row['nearest_mm']) != veto['nearest_mm']):
                continue
            frames = [dict(number=r['number'], at=r['at'], paired=r['at']==r['pair_at'],
                           nearest_mm=r.get('min_return_mm',r['nearest_mm'])) for r in rows]
            meta = dict(invocation=invocation, veto=veto, origin_xy=origin,
                        depth_unit_mm=scale*1000, frames=frames)
            out = folder/('near-depth-'+invocation+'.npz')
            with tempfile.NamedTemporaryFile(dir=folder, delete=False) as f:
                tmp = Path(f.name)
                try:
                    np.savez(f, depth_z16=depths, color_bgr=colors, meta=json.dumps(meta))
                    f.flush()
                    tmp.replace(out)
                finally:
                    tmp.unlink(missing_ok=True)
            print('[近物诊断] 已保存局部深度和彩色帧',out,flush=True)
            return
        print('[近物诊断] 缓存中没有精确匹配的触发帧，未保存。',flush=True)
