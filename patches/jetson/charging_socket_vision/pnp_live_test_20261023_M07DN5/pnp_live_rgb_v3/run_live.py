"""D435i RGB-only read-only pose viewer. No ROS or robot connection."""
import argparse
import json
import multiprocessing as mp
import os
import queue
import time
from contextlib import ExitStack
from pathlib import Path
import cv2
import numpy as np
import socket_pnp as p
from live_core import PoseSession, worker_main, write_json


class RecoveryWorker:
    def __init__(self,timeout):
        self.ctx=mp.get_context('spawn');self.timeout=timeout;self.pending=None;self.job=0
        self.start()
    def start(self):
        self.requests=self.ctx.Queue(maxsize=1);self.responses=self.ctx.Queue(maxsize=1)
        self.process=self.ctx.Process(target=worker_main,args=(self.requests,self.responses),daemon=True)
        self.process.start()
    def stop(self):
        try:self.requests.put_nowait(None)
        except queue.Full:pass
        self.process.join(.2)
        if self.process.is_alive():self.process.terminate();self.process.join(.5)
        for q in (self.requests,self.responses):q.cancel_join_thread();q.close()
        self.pending=None
    def submit(self,image,camera,cfg,epoch,stamp):
        if self.pending is not None:return
        self.job+=1
        self.pending={'job':self.job,'gray':cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),
                      'epoch':epoch,'submitted_at':stamp,'started_monotonic':time.monotonic()}
        try:self.requests.put_nowait({'job':self.job,'image':image.copy(),'camera':camera,'cfg':cfg})
        except queue.Full:self.pending=None
    def poll(self):
        if not self.process.is_alive() or (self.pending is not None and time.monotonic()-self.pending['started_monotonic']>self.timeout):
            self.stop();self.start()
            return {'error':'recovery_worker_timeout_or_exit','result':{'geometry_valid':False}}
        try:answer=self.responses.get_nowait()
        except queue.Empty:return None
        if self.pending is None or answer['job']!=self.pending['job']:return None
        answer.update(self.pending);self.pending=None
        return answer


def verify_camera_model(rs,ci,camera):
    p.camera_parameters(camera)
    probes=np.array([[120,100],[320,240],[520,380]],float)
    expected=np.array([rs.rs2_deproject_pixel_to_point(ci,point.tolist(),1.)[:2] for point in probes])
    actual=(p.undistort_pixels(probes,camera)-[ci.ppx,ci.ppy])/[ci.fx,ci.fy]
    if not np.isfinite(actual).all() or np.max(abs(actual-expected))>1e-4:
        raise ValueError('Distortion conversion differs from RealSense SDK; save the error and camera metadata')


def open_panel_feed(root):
    try:
        from importlib.util import module_from_spec, spec_from_file_location
        spec=spec_from_file_location('panel_camera_feed',root.parents[1]/'panel_camera_feed.py')
        module=module_from_spec(spec)
        spec.loader.exec_module(module)
        return module.CameraFeed('V3')
    except Exception:
        return None


def publish_panel(feed,image,payload,camera,stamp,max_age):
    # The optional preview never supplies a pose or changes the saved image.
    try:
        if feed is None or not feed.ready():return
        points=overlay=None
        if payload['pose_valid'] and payload['measurement_time_host']==stamp and 0<=time.time()-stamp<=max_age:
            try:
                T=np.asarray(payload['T_camera_from_socket'],float)
                axes=p.project([[0,0,0],[.035,0,0],[0,.035,0],[0,0,.035]],T,camera)
                if axes.shape==(4,2) and np.isfinite(axes).all() and np.max(abs(axes))<1e5:
                    points=axes
                    # The seven current image measurements, before any reprojection.
                    uv=np.array(payload['points_px'],dtype=float,copy=True)
                    if uv.shape==(7,2) and np.isfinite(uv).all():overlay=uv
            except Exception:
                pass
        feed.publish(image.copy(),points,stamp,overlay)
    except Exception:
        pass


def recheck_due(session,first_valid,stamp,last_submit,last_completed):
    # Only accelerate the initial out-of-range search. Keep a worker rest gap.
    return (session.test_recheck and not first_valid and session.trusted_pose is None
            and session.outside>=session.cfg['confirm_frames']
            and stamp-last_submit>=1. and stamp-last_completed>=.5)


def main():
    root=Path(__file__).resolve().parent
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=root/'pnp_near.json')
    parser.add_argument('--settings',type=Path,default=root/'live_settings.json')
    parser.add_argument('--output',type=Path,default=root/'live_results')
    parser.add_argument('--fps',type=int,choices=[6,15,30],help='Override color FPS if supported by camera')
    parser.add_argument('--no-display',action='store_true',help='Run headless; stop with SIGINT or SIGTERM')
    args=parser.parse_args();cfg=p.load_config(args.config)
    settings=json.loads(args.settings.read_text(encoding='utf-8-sig'))
    if args.fps:settings['fps']=args.fps
    if not 0<settings['verification_interval_s']<settings['maximum_unverified_s']:
        raise ValueError('Verification interval must be positive and below expiry')
    if not 0<settings['maximum_recovery_reference_age_s']<settings['worker_timeout_s']:
        raise ValueError('Recovery reference expiry must be below worker timeout')
    args.output.mkdir(parents=True,exist_ok=True)
    latest=args.output/'latest_pose_readonly.json'
    def invalid(reason):write_json(latest,{'pose_valid':False,'planning_ready':False,'T_camera_from_socket':None,'reason':reason,'write_time_host':time.time()})
    invalid('starting')
    # Import only inside main: spawned recovery process does not load camera SDK.
    import pyrealsense2 as rs
    cv2.setNumThreads(1)
    pipeline=rs.pipeline();configuration=rs.config()
    configuration.enable_stream(rs.stream.color,640,480,rs.format.bgr8,settings['fps'])
    started=False;worker=None;frame_count=0;window='Socket RGB PnP | S save | R relock | Q quit'
    print('RGB PnP V3.1: 640x480, RGB only, read-only, no robot interface',flush=True)
    exit_reason="exception_or_interrupt"
    opened_at=time.monotonic();first_valid=False
    try:
        print(f"[START] Opening RGB camera host={time.time():.3f}",flush=True)
        profile=pipeline.start(configuration);started=True
        print("[START] Camera started",flush=True)
        ci=profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        camera={'width':ci.width,'height':ci.height,'fx':ci.fx,'fy':ci.fy,'cx':ci.ppx,'cy':ci.ppy,
                'coeffs':list(ci.coeffs),'distortion_model':str(ci.model).replace('distortion.','')}
        write_json(args.output/'camera.json',camera);verify_camera_model(rs,ci,camera)
        print('[START] Intrinsics verified; warming up 20 frames',flush=True)
        # Import OpenCV in the spawned child while the sensor settles. No
        # image is submitted until all twenty warm-up frames are discarded.
        worker=RecoveryWorker(settings['worker_timeout_s'])
        feed=open_panel_feed(root)
        for _ in range(20):pipeline.wait_for_frames(timeout_ms=5000)
        print(f"[START] Warm-up complete elapsed={time.monotonic()-opened_at:.3f}s",flush=True)
        session=PoseSession(camera,cfg,settings,test_recheck=os.environ.get('CHARGE_SCAN_TEST')=='1')
        print("[START] Recovery process started; press Q or Esc to quit",flush=True)
        last_progress=0.
        last_completed=-float('inf')
        last_frame_time=time.time();last_submit=-float('inf');last_notice='';read_errors=0
        if not args.no_display:
            placeholder=np.zeros((480,640,3),np.uint8)
            cv2.putText(placeholder,'Waiting for RGB frames',(30,100),0,.8,(0,255,255),2)
            cv2.imshow(window,placeholder)
        while True:
            try:
                frames=pipeline.wait_for_frames(timeout_ms=200);frame=frames.get_color_frame()
                read_errors=0
            except RuntimeError as error:
                read_errors+=1
                if time.time()-last_frame_time>cfg['max_measurement_age_s']:
                    session.reset();invalid('camera_frame_timeout')
                    if not args.no_display:
                        timeout_view=placeholder.copy();cv2.putText(timeout_view,'Frame timeout - invalid',(30,150),0,.7,(0,0,255),2);cv2.imshow(window,timeout_view)
                if not args.no_display and cv2.waitKey(1)&255 in (27,ord('q')):
                    exit_reason='quit_key_during_timeout';break
                if read_errors>=10:raise RuntimeError('Camera produced no usable frames; check USB/camera ownership') from error
                continue
            if not frame:continue
            stamp=time.time();last_frame_time=stamp
            image=np.asanyarray(frame.get_data()).copy()
            if image.shape!=(480,640,3):raise ValueError('Camera did not return native 640x480 BGR')
            completed=worker.poll()
            if completed is not None:last_completed=stamp
            if completed is not None and 'error' in completed:
                print(completed['error'],flush=True);last_notice=completed['error'];completed=None
            session.advance(image,stamp,int(frame.get_frame_number()),float(frame.get_timestamp()),completed)
            if completed is not None:last_notice=completed.get('source',completed['result'].get('reason',''))
            if worker.pending is None and (session.uv is None or stamp-last_submit>=settings['verification_interval_s']
                                           or recheck_due(session,first_valid,stamp,last_submit,last_completed)):
                worker.submit(image,camera,cfg,session.epoch,stamp);last_submit=stamp
            payload=session.payload(time.time());payload['recovery_busy']=worker.pending is not None;payload['recovery_notice']=last_notice
            write_json(latest,payload)
            publish_panel(feed,image,payload,camera,stamp,cfg['max_measurement_age_s'])
            if not first_valid and payload['pose_valid']:
                first_valid=True
                print(f"[START] First valid RGB pose elapsed={time.monotonic()-opened_at:.3f}s frame={frame_count+1}",flush=True)
            key=-1
            if not args.no_display:
                view=p.draw_result(image,session.uv,session.result,camera)
                text='VISUAL VALID / READ ONLY' if payload['pose_valid'] else payload['reason']
                cv2.putText(view,text,(10,440),0,.48,(0,255,0) if payload['pose_valid'] else (0,255,255),1)
                activity=('BACKGROUND CHECK' if session.uv is not None else 'SEARCHING') if worker.pending else 'TRACKING'
                cv2.putText(view,activity+' / Q quit S save R relock',(10,465),0,.48,(0,255,255),1)
                cv2.imshow(window,view);key=cv2.waitKey(1)&255
            if key in (27,ord('q')):
                exit_reason='quit_key';break
            if key==ord('r'):
                session.reset();invalid('manual_relock');last_submit=-float('inf')
            if key==ord('s') and not args.no_display:
                name=time.strftime('%Y%m%d_%H%M%S')+f'_f{frame_count:06d}'
                cv2.imwrite(str(args.output/(name+'_rgb.png')),image);cv2.imwrite(str(args.output/(name+'_overlay.png')),view)
                write_json(args.output/(name+'_camera.json'),camera);write_json(args.output/(name+'_pose.json'),payload)
                print('Saved',name,flush=True)
            frame_count+=1
            # Some GUI backends do not report window visibility reliably.
            # Exit only via Q/Esc or Ctrl+C; never infer closure from this property.
            if time.time()-last_progress>=2.:
                detail=''
                if session.test_recheck:
                    q=payload['quality']
                    if q.get('best'):
                        detail+=f" z_mm={1000*q['best']['T_camera_from_socket'][2][3]:.2f}"
                    if q.get('reason')=='pose_jump_rejected':
                        detail+=f" jump_mm={1000*q['translation_jump_m']:.2f} jump_deg={q['rotation_jump_deg']:.2f}"
                    detail+=f" outside={session.outside} jumps={session.jumps} reanchors={session.reanchors}"
                print('[LIVE] frames={} status={} recovery_busy={}{}'.format(frame_count,payload['reason'],worker.pending is not None,detail),flush=True)
                last_progress=time.time()
    except KeyboardInterrupt:
        exit_reason='keyboard_interrupt'
    except Exception as error:
        exit_reason='exception:'+type(error).__name__
        print('[ERROR]',repr(error),flush=True)
        raise
    finally:
        print('[EXIT]',exit_reason,flush=True)
        # Invalidate first, release the camera and reap the child even if a
        # write or a prior cleanup step fails.
        with ExitStack() as cleanup:
            if not args.no_display:cleanup.callback(cv2.destroyAllWindows)
            if worker is not None:cleanup.callback(worker.stop)
            if started:cleanup.callback(pipeline.stop)
            invalid('camera_stopped:'+exit_reason)


if __name__=='__main__':
    mp.freeze_support()
    main()
