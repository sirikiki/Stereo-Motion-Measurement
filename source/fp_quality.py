"""Experimental FP input gate. No camera API, depth filling, or pose prediction.

Thresholds are explicit prototype policy, NOT FoundationPose accuracy guarantees.
"""
from dataclasses import dataclass, field
import numpy as np
import cv2


@dataclass(frozen=True)
class GateConfig:
    input_source: str = 'stereo'
    zmin_m: float = .2
    zmax_m: float = 3.
    min_mask_pixels: int = 256
    min_valid_points: int = 128
    min_coverage: float = .30
    min_spatial_fraction: float = .50
    grid_size: int = 4
    good_frames_to_resume: int = 2
    max_gap_ns: int = 2_000_000_000
    flat_eye_std_max: float = 1.

    def __post_init__(self):
        if self.input_source not in ('stereo','rgbd'):raise ValueError('Unsupported FP input source')
        if not (0 < self.zmin_m < self.zmax_m and 0 < self.min_coverage <= 1
                and 0 < self.min_spatial_fraction <= 1 and self.min_mask_pixels >= 16
                and self.min_valid_points >= 4 and 2 <= self.grid_size <= 8
                and self.good_frames_to_resume >= 1 and self.max_gap_ns > 0):
            raise ValueError('Invalid prototype gate configuration')


@dataclass
class FramePacket:
    rgb: np.ndarray
    right_rgb: np.ndarray
    depth_m: np.ndarray
    K: np.ndarray
    mask: np.ndarray | None
    timestamp_ns: int
    calibration_sha256: str
    mask_role: str = 'diagnostic'
    mask_confirmed: bool = False


@dataclass
class Decision:
    quality_pass: bool
    allow_update: bool
    status: str
    reasons: list = field(default_factory=list)
    metrics: dict = field(default_factory=dict)


class InputQualityGate:
    def __init__(self, expected_K, expected_calibration_sha256, expected_wh, config=None):
        self.config=config or GateConfig()
        self.expected_K=np.asarray(expected_K,float).copy()
        if (self.expected_K.shape!=(3,3) or not np.isfinite(self.expected_K).all()
            or self.expected_K[0,0]<=0 or self.expected_K[1,1]<=0
            or not np.allclose(self.expected_K[2],[0,0,1])):
            raise ValueError('Expected K must be finite 3x3')
        self.expected_digest=str(expected_calibration_sha256)
        if len(self.expected_digest)!=64:raise ValueError('Expected calibration SHA256 required')
        self.expected_wh=tuple(expected_wh)
        if len(self.expected_wh)!=2 or any(not isinstance(n,int) or n<16 for n in self.expected_wh):
            raise ValueError('Explicit expected image width/height required')
        self.reset()

    def reset(self):
        self.last_timestamp=None
        self.good_streak=0

    def _bad(self, reasons, metrics=None):
        self.good_streak=0
        return Decision(False,False,'INVALID',reasons,metrics or {})

    def color_inputs(self, packet):
        if self.config.input_source == 'stereo':
            return (('left', packet.rgb), ('right', packet.right_rgb))
        return (('color', packet.rgb),)

    def evaluate(self,p):
        c=self.config
        if not isinstance(p.timestamp_ns,(int,np.integer)) or isinstance(p.timestamp_ns,(bool,np.bool_)) or p.timestamp_ns<=0:
            return self._bad(['invalid_timestamp'])
        if self.last_timestamp is not None and p.timestamp_ns<=self.last_timestamp:
            return self._bad(['duplicate_or_out_of_order_timestamp'])
        gap=self.last_timestamp is not None and p.timestamp_ns-self.last_timestamp>c.max_gap_ns
        self.last_timestamp=int(p.timestamp_ns)
        if gap:self.good_streak=0
        if p.calibration_sha256!=self.expected_digest:return self._bad(['calibration_binding_mismatch'])
        if not isinstance(p.K,np.ndarray) or p.K.shape!=(3,3) or not np.isfinite(p.K).all() or not np.allclose(p.K,self.expected_K,rtol=0,atol=1e-7):
            return self._bad(['intrinsics_or_raster_mismatch'])
        if not isinstance(p.rgb,np.ndarray) or p.rgb.dtype!=np.uint8 or p.rgb.ndim!=3 or p.rgb.shape[2]!=3:
            return self._bad(['left_rgb_invalid'])
        if p.rgb.shape[1::-1]!=self.expected_wh:return self._bad(['image_raster_mismatch'])
        if c.input_source=='stereo' and (not isinstance(p.right_rgb,np.ndarray) or p.right_rgb.dtype!=np.uint8 or p.right_rgb.shape!=p.rgb.shape):
            return self._bad(['right_rgb_missing_or_mismatched'])
        if not isinstance(p.depth_m,np.ndarray) or p.depth_m.dtype.kind!='f' or p.depth_m.shape!=p.rgb.shape[:2]:
            return self._bad(['depth_requires_float_metres_on_rgb_raster'])
        if not np.isfinite(p.depth_m).all() or np.any(p.depth_m<0):return self._bad(['nonfinite_or_negative_depth'])
        if p.mask is None:return self._bad(['target_region_missing'])
        if not isinstance(p.mask,np.ndarray) or p.mask.shape!=p.depth_m.shape or p.mask.dtype.kind not in 'bu':
            return self._bad(['target_mask_invalid'])
        mask=p.mask>0;area=int(mask.sum())
        if area<c.min_mask_pixels:return self._bad(['target_region_too_small'],{'mask_pixels':area})
        metrics=dict(mask_pixels=area,mask_role=p.mask_role,independent_accuracy_verified=False,
                     calibration_binding='digest/K matched; does not certify physical rig calibration')
        metrics['input_source']=c.input_source
        for name,rgb in self.color_inputs(p):
            gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
            std=float(gray.std());span=float(np.percentile(gray,99)-np.percentile(gray,1))
            metrics[name+'_gray_std']=std
            if std<c.flat_eye_std_max and span<4:return self._bad([name+'_image_nearly_uniform'],metrics)
        valid=np.isfinite(p.depth_m)&(p.depth_m>=c.zmin_m)&(p.depth_m<=c.zmax_m)
        target=valid&mask;n=int(target.sum());coverage=n/area
        metrics.update(valid_target_points=n,coverage=coverage)
        reasons=[]
        if n<c.min_valid_points:reasons.append('insufficient_target_depth_points')
        if coverage<c.min_coverage:reasons.append('insufficient_target_depth_coverage')
        ys,xs=np.where(mask);x0,x1=int(xs.min()),int(xs.max())+1;y0,y1=int(ys.min()),int(ys.max())+1
        ex=np.linspace(x0,x1,c.grid_size+1).astype(int);ey=np.linspace(y0,y1,c.grid_size+1).astype(int)
        eligible=occupied=0
        for j in range(c.grid_size):
            for i in range(c.grid_size):
                a=mask[ey[j]:ey[j+1],ex[i]:ex[i+1]];v=target[ey[j]:ey[j+1],ex[i]:ex[i+1]]
                count=int(a.sum())
                if count>=max(4,int(np.ceil(area*.005))):
                    eligible+=1
                    occupied+=int(v.sum()>=max(3,int(np.ceil(count*.10))))
        spatial=occupied/max(1,eligible)
        metrics.update(eligible_cells=eligible,occupied_cells=occupied,spatial_fraction=spatial)
        if eligible<4 or spatial<c.min_spatial_fraction:reasons.append('depth_support_spatially_concentrated')
        if reasons:return self._bad(reasons,metrics)
        self.good_streak+=1
        metrics['good_streak']=self.good_streak
        ready=self.good_streak>=c.good_frames_to_resume
        return Decision(True,ready,'READY' if ready else 'WARMING',[],metrics)


class GuardedPoseSession:
    """Gate actual FP calls and expose NO valid pose after a bad input/model call.

    Only brief depth-support failures may retain an internal seed; no invalid pose is published.
    A diagnostic paper ROI is forbidden as a confirmed object segmentation.
    """
    def __init__(self,estimator,gate,register_iterations=5,track_iterations=2):
        if not hasattr(estimator,'pose_last'):raise TypeError('FP-like estimator.pose_last required')
        self.estimator=estimator;self.gate=gate
        self.register_iterations=register_iterations;self.track_iterations=track_iterations
        self.pose=None;self.needs_registration=True
        self.invalidate()

    def invalidate(self):
        self.pose=None;self.needs_registration=True;self.estimator.pose_last=None;self.last_accepted_ns=None

    def checkpoint(self):
        seed=self.estimator.pose_last
        if seed is None or self.pose is None or self.last_accepted_ns is None:return None
        seed=seed.clone() if hasattr(seed,'clone') else seed.copy()
        return seed,self.pose.copy(),self.last_accepted_ns

    def reject_geometry(self,checkpoint,timestamp_ns):
        """Restore only a previously verified seed, never the rejected result.

        Timestamp is not refreshed, so repeated failures necessarily expire.
        This method returns seed availability, NOT a valid measurement.
        """
        if checkpoint is not None and 0<timestamp_ns-checkpoint[2]<=500_000_000:
            self.estimator.pose_last,self.pose,self.last_accepted_ns=checkpoint
            self.needs_registration=False
            return True
        self.invalidate();self.gate.good_streak=0
        return False

    @staticmethod
    def _valid_pose(pose):
        return (pose.shape==(4,4) and np.isfinite(pose).all()
            and np.allclose(pose[3],[0,0,0,1],atol=1e-6)
            and np.allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-3)
            and abs(np.linalg.det(pose[:3,:3])-1)<1e-3 and pose[2,3]>0)

    def update(self,packet,translation_delta=None,recovery_checkpoint=None):
        decision=self.gate.evaluate(packet)
        if not decision.allow_update:
            # Keep a seed for <=1 second ONLY for a confirmed, still observed object
            # with temporarily sparse depth. Missing/blank eyes, bad calibration,
            # missing ROI, timestamps and all other faults always discard it.
            soft={'insufficient_target_depth_coverage','depth_support_spatially_concentrated'}
            short=(self.last_accepted_ns is not None and
                   0 < packet.timestamp_ns-self.last_accepted_ns <= 1_000_000_000)
            recoverable=(packet.mask_role=='object' and packet.mask_confirmed and short and
                         ((decision.reasons and set(decision.reasons)<=soft) or decision.status=='WARMING'))
            # Brief feature loss is not proof of a different object. Retain only
            # an internal seed, never XYZ, and never through blank/missing eyes.
            brief_region=(decision.reasons==['target_region_too_small'] and short and
                          packet.timestamp_ns-self.last_accepted_ns<=500_000_000)
            if brief_region:
                for _, image in self.gate.color_inputs(packet):
                    gray=cv2.cvtColor(image,cv2.COLOR_RGB2GRAY)
                    if gray.std()<self.gate.config.flat_eye_std_max or np.percentile(gray,99)-np.percentile(gray,1)<4:
                        brief_region=False;break
            recoverable=recoverable or (brief_region and packet.mask_role=='object' and packet.mask_confirmed)
            if not recoverable:self.invalidate()
            return dict(pose_valid=False,pose=None,action='SKIP',decision=decision)
        if packet.mask_role!='object' or not packet.mask_confirmed:
            self.invalidate()
            return dict(pose_valid=False,pose=None,action='SEGMENTATION_REQUIRED',decision=decision)
        # Sanitize only out-of-range depth. Raw packet remains unchanged; no fill.
        c=self.gate.config
        depth=np.where((packet.depth_m>=c.zmin_m)&(packet.depth_m<=c.zmax_m),packet.depth_m,0).astype(np.float32)
        # A rediscovered RGB-D target may propose a previously verified pose
        # seed. Current input has passed all checks before restoring the seed.
        recovering=self.needs_registration and recovery_checkpoint is not None
        if recovering:
            seed,pose,accepted_ns=recovery_checkpoint
            self.estimator.pose_last=seed.clone() if hasattr(seed,'clone') else seed.copy()
            self.pose=pose.copy()
            self.last_accepted_ns=accepted_ns
            self.needs_registration=False
        action='REGISTER' if self.needs_registration else 'TRACK'
        try:
            if self.needs_registration:
                self.estimator.pose_last=None
                pose=self.estimator.register(K=packet.K,rgb=packet.rgb,depth=depth,
                    ob_mask=packet.mask.astype(bool),iteration=self.register_iterations)
            else:
                if translation_delta is not None:
                    delta=np.asarray(translation_delta,float)
                    if delta.shape!=(3,) or not np.isfinite(delta).all() or np.linalg.norm(delta)>.25:
                        raise ValueError('Invalid translation search seed')
                    # Apply once, only after input quality passes. Invalid input cannot
                    # repeatedly accumulate the same displacement in the retained seed.
                    seed=self.estimator.pose_last.clone()
                    seed[..., :3,3]+=seed.new_tensor(delta)
                    self.estimator.pose_last=seed
                pose=self.estimator.track_one(K=packet.K,rgb=packet.rgb,depth=depth,iteration=self.track_iterations)
            pose=np.asarray(pose,float)
            # Upstream can return a fallback matrix without initializing pose_last.
            if not self._valid_pose(pose) or self.estimator.pose_last is None:
                raise ValueError('Invalid pose or estimator not initialized')
        except Exception as error:
            self.invalidate();self.gate.good_streak=0
            return dict(pose_valid=False,pose=None,action='MODEL_ERROR',error=type(error).__name__+': '+str(error),decision=decision)
        self.pose=pose.copy();self.needs_registration=False;self.last_accepted_ns=int(packet.timestamp_ns)
        return dict(pose_valid=True,pose=pose.copy(),action=action,decision=decision,recovering=recovering)
