"""FoundationPose path using measured RGB-D, not a fabricated stereo pair."""
import json,time,hashlib
from pathlib import Path
import numpy as np
import cv2
from fp_bridge import FPPipeline,Backend,sha
from fp_runtime import registration_path,linux_path
from fp_region import RegionTracker,box_points
from rgbd import read_calibration,render_depth,preview_rgb

class RGBDFPPipeline(FPPipeline):
    def submit_rgbd(self,frame):
        ns=frame['timestamp_ns']
        if ns<=self.last_submitted or ns-self.last_submitted<25_000_000:return
        self.last_submitted=ns
        # Raw acquisition and display-only assets are not inference inputs.
        keys = ('bgr','depth_m','K','depth_index','color_index','pair_arrival_skew_ms','hardware_sync_verified')
        copy = {key:frame[key].copy() if isinstance(frame[key],np.ndarray) else frame[key] for key in keys}
        with self.lock:self.dropped_pending+=int(self.pending is not None);self.pending=(copy,ns)
    def run(self):
        backend=None
        try:
            folder=registration_path(self.config['fp_registration']);spec=json.loads((folder/'object.json').read_text(encoding='utf-8'));digest=sha(self.calibration);p=read_calibration(self.calibration)
            from camera_setup import profile
            if spec['calibration_sha256']!=digest or profile(spec['camera_profile'])!=profile(self.config):raise ValueError('RGB-D device/profile changed. Freeze and register the object again.')
            K=np.asarray(p['K'],float);w,h=p['raster_wh']
            with np.load(folder/'reference.npz',allow_pickle=False) as f:reference=f['rgb'];mask=f['mask']
            if reference.shape!=(h,w,3) or mask.shape!=(h,w):raise ValueError('RGB-D registration raster mismatch')
            region=RegionTracker(reference,mask)
            spec.update(input_source='rgbd',model_linux=linux_path(spec['model']),K=K.tolist(),raster_wh=[w,h],zmin=self.config['depth_min_m'],zmax=self.config['depth_max_m'],depth_noise_floor_m=.003)
            backend=Backend(spec,self.folder,self.stop);self.info=backend.info;self.state='FP ready / locating object'
            P=np.c_[K,np.zeros(3)]
            last_template_pose=None
            last_identity_ns=0
            while not self.stop.is_set():
                with self.lock:item=self.pending;self.pending=None
                if item is None:self.stop.wait(.005);continue
                frame,ns=item;begin=time.perf_counter();rgb=cv2.cvtColor(frame['bgr'],cv2.COLOR_BGR2RGB)
                if frame['depth_m'].shape!=(h,w) or not np.allclose(frame['K'],K):raise ValueError('RGB-D raster/intrinsics changed during tracking')
                region_start=time.perf_counter()
                target=region.locate(rgb)
                region_ms=(time.perf_counter()-region_start)*1000
                if target is None:
                    last_identity_ns=0
                elif region.method=='template_sift' and region.inliers>=10:
                    last_identity_ns=ns
                identity_hint=bool(last_identity_ns and ns-last_identity_ns<=650_000_000)
                if target is None:target=np.zeros((h,w),np.uint8)
                packet=dict(rgb=rgb,right_rgb=np.empty((0,0,3),np.uint8),depth_m=frame['depth_m'],relocalize=False,identity_hint=identity_hint)
                ipc_start=time.perf_counter()
                r,surface=backend.infer(packet,target,ns)
                r['metrics'].update(depth_compute_ms=0.,input_source='device_rgbd',region_method=region.method,region_inliers=region.inliers,region_compute_ms=region_ms,rgbd_identity_hint=identity_hint,
                                    backend_roundtrip_ms=(time.perf_counter()-ipc_start)*1000,model_ms=r['model_ms'],queue_age_ms=(begin-ns/1e9)*1000)
                if r['valid']:
                    pose=np.asarray(r['pose'])
                    metrics=r['metrics']
                    distinct=(last_template_pose is None or
                              np.linalg.norm(pose[:3,:3]-last_template_pose[:3,:3])>.20)
                    learn=(distinct and region.frames-region.last_learn>=8 and metrics.get('silhouette_iou',0)>.6
                           and metrics.get('depth_residual_m',1)<.5*metrics.get('depth_tolerance_m',0))
                    region.accept(rgb,surface,observed=target,learn=learn)
                    if learn:last_template_pose=pose.copy()
                    r['xyz']=(pose@np.r_[r['centre_model_m'],1])[:3];r['boxes']=[box_points(r['bounds'],pose,P),None]
                    if r['boxes'][0] is None:r.update(valid=False,xyz=None,boxes=[None,None],reason='fp_box_projection_invalid')
                else:
                    supported=r['reason']=='WARMING' or r['reason'].startswith(('insufficient_target_depth','depth_support_spatially_concentrated'))
                    region.observe(rgb,target) if supported and target.any() else region.reset();r.update(xyz=None,boxes=[None,None])
                completed = time.perf_counter_ns()
                depth_image=frame['depth_m']
                if w>960:
                    depth_image=cv2.resize(depth_image,(960,round(h*960/w)),interpolation=cv2.INTER_NEAREST)
                depth_view,depth_range=render_depth(depth_image,self.config)
                r.update(raw_views=[preview_rgb(frame['bgr'], self.config.get('rgb_preview','bright')),depth_view],
                         depth_display_range=depth_range, depth_display_crop=None, completed_ns=completed,
                         rgbd_metadata={k:frame[k] for k in ['depth_index','color_index','pair_arrival_skew_ms','hardware_sync_verified']})
                r['input_age_s']=(completed-ns)/1e9;self.state=r['reason']
                with self.lock:self.result=r
        except InterruptedError:pass
        except Exception as e:self.error=str(e);self.state='FP error: '+str(e)
        finally:
            if backend:backend.close()
