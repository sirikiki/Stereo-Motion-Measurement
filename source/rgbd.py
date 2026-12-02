"""Orbbec RGB-D input: no synthetic stereo, no depth filling, no persistent device writes."""
import re
import ctypes
import functools
import json,time,hashlib
import sys
from pathlib import Path
from depth_plane_preview import TabletopPreview
import numpy as np
import cv2

OPTIONS = dict(camera_source='packed_uvc', rgbd_serial='', rgbd_mode='640x400', rgbd_fps=30,
               rgbd_color='auto', rgb_exposure_mode='device', rgb_exposure=-1, rgb_gain=-1,
               rgb_preview='adaptive', rgb_detection_target=108, depth_preview_mode='auto', depth_preview_min_m=.3, depth_preview_max_m=1.2,
               depth_preview_stability='stable', depth_preview_view='full')
PROFILE_KEYS = ('camera_source', 'rgbd_serial', 'rgbd_mode', 'rgbd_fps')
AUTO_EXPOSURE, EXPOSURE, GAIN = 2000, 2001, 2002


def default_color(depth_mode):
    return '640x480' if depth_mode == '640x400' else '1280x720'


def color_mode(config):
    mode = config.get('rgbd_color', 'auto')
    return default_color(config.get('rgbd_mode', '640x400')) if mode == 'auto' else mode


def validate_controls(config):
    if config.get('rgb_exposure_mode', 'device') not in ('device', 'auto', 'manual'):
        raise ValueError('Invalid RGB exposure mode')
    for key in ('rgb_exposure', 'rgb_gain'):
        value = config.get(key, -1)
        if type(value) is not int or not -1 <= value <= 1000000:
            raise ValueError('Invalid camera control value')
    if config.get('rgb_preview', 'bright') not in ('raw', 'bright', 'detail', 'adaptive'):
        raise ValueError('Invalid RGB preview option')
    if config.get('depth_preview_mode', 'auto') not in ('auto', 'fixed'):
        raise ValueError('Invalid depth preview mode')
    if config.get('depth_preview_stability','stable') not in ('stable','plane','raw'):
        raise ValueError('Invalid depth stability mode')
    if config.get('depth_preview_view','trim') not in ('trim','full'):
        raise ValueError('Invalid depth viewport')
    near = config.get('depth_preview_min_m', .3)
    far = config.get('depth_preview_max_m', 1.2)
    if not .1 <= near < far <= 10:
        raise ValueError('Depth display requires a valid near/far interval')
def is_rgbd(c):return c.get('camera_source','packed_uvc')=='orbbec'
def rgbd_profile(c):
    p = {key: c.get(key, OPTIONS[key]) for key in PROFILE_KEYS}
    if p['camera_source'] not in ('packed_uvc','orbbec'):raise ValueError('Unknown camera source')
    color = color_mode(c)
    for size in (p['rgbd_mode'], color):
        if not isinstance(size,str) or not re.fullmatch(r'[1-9][0-9]{1,3}x[1-9][0-9]{1,3}',size):
            raise ValueError('Invalid stream dimensions')
    if type(p['rgbd_fps']) is not int or not 1 <= p['rgbd_fps'] <= 240 or not isinstance(p['rgbd_serial'],str):
        raise ValueError('Invalid RGB-D frame rate or serial number')
    if color != default_color(p['rgbd_mode']):
        p['rgbd_color'] = color
    return p
def canonical(document):return json.dumps(document,sort_keys=True,separators=(',',':'),allow_nan=False)
def calibration_file(root,document):
    digest=hashlib.sha256(canonical(document).encode()).hexdigest()
    path=Path(root)/'calibration'/('orbbec_'+digest[:20]+'.json');path.parent.mkdir(exist_ok=True)
    if not path.exists():path.write_text(canonical(document),encoding='utf-8')
    return path
def read_calibration(path):
    p=json.loads(Path(path).read_text(encoding='utf-8'))
    K=np.asarray(p.get('K'),float);w,h=p.get('raster_wh',[0,0])
    if p.get('schema')!='orbbec_rgbd_v1' or not p.get('serial') or K.shape!=(3,3) or not np.isfinite(K).all() or min(K[0,0],K[1,1])<=0 or not np.allclose(K[2],[0,0,1]) or min(w,h)<160:raise ValueError('Invalid RGB-D calibration document')
    return p
def depth_color(depth, zmin=.25, zmax=2.5):
    depth = np.asarray(depth, dtype=np.float32)
    valid = cv2.inRange(depth, float(np.finfo(np.float32).tiny), float(np.finfo(np.float32).max))
    clipped = cv2.max(cv2.min(depth, float(zmax)), float(zmin))
    slope = .76 * 255 / (zmax - zmin)
    indices = cv2.convertScaleAbs(clipped, alpha=-slope, beta=.88 * 255 + slope * zmin)
    image = cv2.applyColorMap(indices, cv2.COLORMAP_TURBO)
    return cv2.bitwise_and(image,image,mask=valid)


def render_depth(depth, config):
    near, far = config.get('depth_preview_min_m', .3), config.get('depth_preview_max_m', 1.2)
    if config.get('depth_preview_mode', 'auto') == 'auto':
        sample = depth[::4, ::4]
        values = sample[np.isfinite(sample) & (sample > 0)]
        if values.size >= 32:
            lo, hi = np.percentile(values, [5, 95])
            middle = (lo + hi) / 2
            width = max(hi - lo, .10)
            near = max(.1, float(middle - width / 2))
            far = float(middle + width / 2)
    return depth_color(depth, near, far), (near, far)


class DepthPreview:
    # Owns display state only. Frame depth returned by the source is never modified.
    def __init__(self):
        self.shape = None

    def _reset(self, shape):
        self.shape = shape
        self.previous_color = None
        self.previous_ns = self.last_range_ns = 0
        self.limits = None
        self.history_ns = self.history_z = self.history_support = None
        self.tabletop = TabletopPreview()
        self.plane_mask = None

    def _range(self, depth, config, ns):
        fixed = (config.get('depth_preview_min_m',.3), config.get('depth_preview_max_m',1.2))
        if config.get('depth_preview_mode','auto') == 'fixed':
            self.limits = None
            return fixed
        if self.limits is None or ns-self.last_range_ns > 400_000_000:
            patch = depth[::4,::4]
            values = patch[np.isfinite(patch)&(patch>0)]
            self.last_range_ns = ns
            if values.size >= 32:
                lo,hi = np.percentile(values,[5,95])
                center=(lo+hi)/2
                width=max(float(hi-lo),.10)
                proposed=(max(.1,float(center-width/2)),float(center+width/2))
                if self.limits is None:
                    self.limits=proposed
                else:
                    self.limits=tuple(old if abs(new-old)<.007 else .78*old+.22*new
                                      for old,new in zip(self.limits,proposed))
        return self.limits or fixed

    def render(self, depth, bgr, ns, config, K=None):
        if depth.shape[1]>960:
            w,h = 960,round(depth.shape[0]*960/depth.shape[1])
            if K is not None:
                K = np.diag([w/depth.shape[1], h/depth.shape[0], 1]) @ K
            depth = cv2.resize(depth,(w,h),interpolation=cv2.INTER_NEAREST)
            bgr = cv2.resize(bgr,(w,h),interpolation=cv2.INTER_AREA)
        if self.shape != depth.shape or not 0 < ns-self.previous_ns <= 350_000_000:
            self._reset(depth.shape)
        limits = self._range(depth,config,ns)
        shown = depth
        held = None
        mode=config.get('depth_preview_stability','stable')
        if mode in ('stable','plane'):
            shown,held=self.stabilize(depth,bgr,ns)
        else:
            self.history_ns=self.history_z=self.history_support=self.previous_color=None
        self.previous_ns=ns
        self.plane_mask=None
        if mode=='plane' and K is not None:
            estimated,mask=self.tabletop.propose(depth,bgr,K,ns)
            if mask is not None:
                self.plane_mask=mask&(shown<=0)
                shown[self.plane_mask]=estimated[self.plane_mask]
        elif self.tabletop.last_fit:
            self.tabletop=TabletopPreview()
        colored=depth_color(shown,*limits)
        if held is not None:
            colored[held] = (colored[held].astype(np.uint16)*225//255).astype(np.uint8)
        if self.plane_mask is not None and self.plane_mask.any():
            yy,xx=np.ogrid[:depth.shape[0],:depth.shape[1]]
            hatched=self.plane_mask&((xx+yy)%9<2)
            colored[self.plane_mask]=(colored[self.plane_mask].astype(np.uint16)*213//255).astype(np.uint8)
            colored[hatched]=(colored[hatched].astype(np.uint16)*3//5+55).astype(np.uint8)
        return colored,limits,None

    def stabilize(self, depth, bgr, ns):
        # Adapt RealSense's recent-validity window to the aligned RGB image.
        # Color motion or a new incompatible depth drops the stale history.
        if self.history_z is None:
            self.history_z=np.zeros_like(depth)
            self.history_ns=np.zeros(depth.shape,dtype=np.int64)
            self.history_support=np.zeros(depth.shape,dtype=np.uint8)
        guide=cv2.GaussianBlur(bgr,(3,3),0)
        if self.previous_color is not None:
            blue,green,red=cv2.split(cv2.absdiff(guide,self.previous_color))
            rgb_delta=cv2.max(cv2.max(blue,green),red)
            motion=cv2.dilate(np.uint8(rgb_delta>14),np.ones((5,5),np.uint8))
        else:
            motion=np.zeros(depth.shape,dtype=np.uint8)
        self.previous_color=guide
        history=self.history_z
        kernel=_load_temporal_kernel()
        if kernel is not None:
            shown=np.empty(depth.shape,dtype=np.float32)
            held=np.empty(depth.shape,dtype=np.uint8)
            kernel(np.ascontiguousarray(depth,dtype=np.float32),motion,depth.size,ns,
                   history,self.history_ns,self.history_support,shown,held)
            return shown,held.view(np.bool_)
        motion=motion.astype(bool)
        valid=np.isfinite(depth)&(depth>0)
        elapsed=ns-self.history_ns
        same=(history>0)&(elapsed<=320_000_000)&(np.abs(depth-history)<=np.maximum(.010,depth*.018))
        reset=motion|(elapsed>320_000_000)|(valid&~same)
        self.history_support[reset]=0
        stable=valid&same&~motion
        history[stable]=.5*history[stable]+.5*depth[stable]
        history[valid&~stable]=depth[valid&~stable]
        self.history_ns[valid]=ns
        # At least two agreeing observed samples among the last eight frames.
        bits=self.history_support
        corroborated=(bits&(bits-1))!=0
        held=(~valid)&(~motion)&corroborated
        shown=depth.copy()
        shown[valid|held]=history[valid|held]
        bits[:]=(bits<<1)|valid
        return shown,held


_GAMMA = np.uint8(np.round(255 * (np.arange(256) / 255) ** .72))


def preview_rgb(image, mode='bright'):
    if mode == 'raw':
        return image
    if mode == 'adaptive':
        sample=cv2.cvtColor(image[::12,::12],cv2.COLOR_BGR2GRAY)
        mid=max(8,float(np.median(sample)))
        gamma=np.clip(np.log(135/255)/np.log(min(250,mid)/255),.50,1.12)
        lut=np.rint(255*(np.arange(256)/255)**gamma).astype(np.uint8)
        return cv2.LUT(image,lut)
    bright = cv2.LUT(image, _GAMMA)
    if mode == 'detail':
        return cv2.addWeighted(bright, 1.38, cv2.GaussianBlur(bright, (0, 0), .8), -.38, 0)
    return bright


def _camera_matrix(intrinsic):
    matrix = np.array([[intrinsic['fx'], 0, intrinsic['cx']],
                       [0, intrinsic['fy'], intrinsic['cy']], [0, 0, 1]], dtype=float)
    if not np.isfinite(matrix).all() or min(matrix[0,0], matrix[1,1]) <= 0:
        raise RuntimeError('SDK returned invalid camera intrinsics')
    return matrix


def _distortion(parameters):
    return np.array([parameters[k] for k in ('k1','k2','p1','p2','k3','k4','k5','k6')])


def _intrinsic_size(intrinsic):
    return intrinsic['width'], intrinsic['height']


def _matches_intrinsics(intrinsic, size):
    return _intrinsic_size(intrinsic) == size and all(
        np.isfinite(intrinsic[key]) for key in ('fx','fy','cx','cy')
    ) and min(intrinsic['fx'],intrinsic['fy']) > 0


def _application_root():
    return Path(sys.executable).resolve().parent if getattr(sys,'frozen',False) else Path(__file__).resolve().parents[1]


def _load_depth_kernel():
    path = _application_root()/'native/depth_reprojection.dll'
    if not path.is_file():
        return None
    library = ctypes.CDLL(str(path))
    kernel = library.reproject_depth
    arr = np.ctypeslib.ndpointer(dtype=np.float32, flags='C_CONTIGUOUS')
    kernel.argtypes = [arr, arr, ctypes.c_size_t, arr, *([ctypes.c_float]*6),
                       ctypes.c_int, ctypes.c_int, arr]
    kernel.restype = None
    return kernel


@functools.lru_cache(maxsize=1)
def _load_temporal_kernel():
    path=_application_root()/'native/depth_reprojection.dll'
    try:
        kernel=ctypes.CDLL(str(path)).stabilize_depth
    except (OSError,AttributeError):
        return None
    def array(dtype):
        return np.ctypeslib.ndpointer(dtype=dtype,flags='C_CONTIGUOUS')
    f32,u8,i64=array(np.float32),array(np.uint8),array(np.int64)
    kernel.argtypes=[f32,u8,ctypes.c_size_t,ctypes.c_int64,f32,i64,u8,f32,u8]
    kernel.restype=None
    return kernel


class NativeDepthProjection:
    # Project factory-calibrated measured points into the undistorted color grid.

    def __init__(self, parameters, depth_size, color_size, color_K):
        intr = parameters['depthIntrinsic']
        if _intrinsic_size(intr) != depth_size:
            raise RuntimeError(f'Native depth calibration has size {_intrinsic_size(intr)}, expected {depth_size}')
        depth_K = _camera_matrix(intr)
        rot = np.array(parameters['transform']['rot'], dtype=float).reshape(3,3)
        self.translation = np.asarray(parameters['transform']['trans'], dtype=np.float32) / 1000
        if (not np.isfinite(self.translation).all() or not np.allclose(rot @ rot.T, np.eye(3), atol=1e-3)
                or not np.isclose(np.linalg.det(rot), 1, atol=1e-3)):
            raise RuntimeError('SDK returned invalid depth-to-color extrinsics')
        w, h = depth_size
        y, x = np.indices((h, w), dtype=np.float32)
        pixels = np.stack((x, y), axis=-1).reshape(-1, 1, 2)
        normalized = cv2.undistortPoints(pixels, depth_K, _distortion(parameters['depthDistortion'])).reshape(-1, 2)
        rays = np.c_[normalized, np.ones(h*w, dtype=np.float32)]
        self.rays = np.ascontiguousarray(rays @ rot.T, dtype=np.float32)
        self.kernel = _load_depth_kernel()
        self.depth_shape = h, w
        self.w, self.h = color_size
        self.K = np.asarray(color_K,dtype=np.float32)
        # A bounded per-sample footprint covers neighboring output pixels only when
        # magnification justifies it. Never interpolate across missing input samples.
        self.footprint = np.clip(.5 * np.diag(color_K)[:2]/np.diag(depth_K)[:2], .5, .99).astype(np.float32)

    def __call__(self, depth):
        if depth.shape != self.depth_shape:
            raise RuntimeError(f'Expected native depth size {self.depth_shape[::-1]}, received {depth.shape[::-1]}')
        if self.kernel is not None:
            output = np.empty((self.h,self.w), dtype=np.float32)
            self.kernel(np.ascontiguousarray(depth,dtype=np.float32), self.rays,
                        depth.size, self.translation, self.K[0,0], self.K[1,1], self.K[0,2], self.K[1,2],
                        *self.footprint, self.w, self.h, output)
            return output
        z = depth.ravel()
        usable = np.isfinite(z) & (z >= .1) & (z <= 10)
        points = self.rays[usable] * z[usable, None] + self.translation
        points = points[(points[:,2] >= .1) & (points[:,2] <= 10)]
        values = points[:,2]
        x = points[:,0] / values * self.K[0,0] + self.K[0,2]
        y = points[:,1] / values * self.K[1,1] + self.K[1,2]
        left, top = np.floor(x).astype(np.int32), np.floor(y).astype(np.int32)
        aligned = np.full(self.h*self.w, np.inf, dtype=np.float32)
        for dx, dy in ((0,0), (1,0), (0,1), (1,1)):
            u, v = left + dx, top + dy
            keep = ((u >= 0) & (u < self.w) & (v >= 0) & (v < self.h)
                    & (np.abs(u-x) <= self.footprint[0]) & (np.abs(v-y) <= self.footprint[1]))
            np.minimum.at(aligned, v[keep]*self.w + u[keep], values[keep])
        aligned[~np.isfinite(aligned)] = 0
        return aligned.reshape(self.h, self.w)
def xyz_image(depth,K):
    yy,xx=np.indices(depth.shape);out=np.stack([(xx-K[0,2])*depth/K[0,0],(yy-K[1,2])*depth/K[1,1],depth],axis=-1)
    out[depth<=0]=np.nan;return out
def circle_point(detection,frame,zmin,zmax):
    if detection is None:return None,{'reason':'marker_not_detected'}
    u,v=detection['center'];r=detection['radius_px'];h,w=frame['depth_m'].shape
    yy,xx=np.ogrid[:h,:w];mask=(xx-u)**2+(yy-v)**2<max(2,r*.65)**2
    z=frame['depth_m'];valid=mask&(z>=zmin)&(z<=zmax)
    if valid.sum()<12 or valid.sum()/max(1,mask.sum())<.3:return None,{'reason':'rgbd_target_depth_missing'}
    vals=z[valid];med=float(np.median(vals));mad=float(np.median(abs(vals-med)))
    if mad>max(.004,.01*med):return None,{'reason':'rgbd_target_depth_inconsistent'}
    K=frame['K'];return np.array([(u-K[0,2])*med/K[0,0],(v-K[1,2])*med/K[1,1],med]),{'reason':'rgbd_ok','depth_mad_m':mad}

def stream_choices(capabilities, depth=None, fps=None):
    depths, colors=capabilities[3],capabilities[2]
    shared=set(item[2] for item in depths)&set(item[2] for item in colors)
    sizes=sorted({(w,h) for w,h,rate,*_ in depths if rate in shared},key=lambda size:size[0]*size[1])
    if not sizes:
        raise RuntimeError('No decodable depth and RGB streams share a frame rate on this device.')
    def label(size):
        return 'x'.join(map(str,size))
    depth_options=list(map(label,sizes))
    depth=depth if depth in depth_options else depth_options[0]
    rates=sorted({rate for w,h,rate,*_ in depths if label((w,h))==depth and rate in shared})
    fps=fps if fps in rates else min(rates,key=lambda rate:abs(rate-30))
    color_options=list(map(label,sorted({(w,h) for w,h,rate,*_ in colors if rate==fps},key=lambda size:size[0]*size[1])))
    return depth_options,rates,color_options,depth,fps


def resolve_stream_modes(config, capabilities):
    options,rates,colors,depth,fps=stream_choices(capabilities,config.get('rgbd_mode'),config.get('rgbd_fps'))
    color=color_mode(dict(config,rgbd_mode=depth))
    if color not in colors:
        color=next((size for size in colors if size=='640x480'),colors[0])
    return dict(rgbd_mode=depth,rgbd_fps=fps,rgbd_color=color)


class OrbbecSource:
    def __init__(self,config, *, inspect_native=False, enumerate_only=False, choose_available=False):
        import orbbec_sdk as o
        self.o=o;self.config=dict(config);self.refs=[];self.started=False;self.last_index=None;self.start=time.perf_counter();self.count=0
        self.previous_controls = {}
        validate_controls(config)
        rgbd_profile(config)
        try:
            o.set_logger_to_console(3);self.ctx=self.keep('context',o.create_context());dl=self.keep('device_list',o.query_device_list(self.ctx));n=o.device_list_device_count(dl)
            selected=None;wanted=config.get('rgbd_serial','')
            if n==0:raise RuntimeError('No Orbbec depth device. Check USB and the legacy Orbbec depth driver.')
            for i in range(n):
                dev=o.device_list_get_device(dl,i);info=o.device_get_device_info(dev);serial=o.device_info_serial_number(info)
                if (wanted and serial==wanted) or (not wanted and n==1):selected=(dev,info);break
                o.delete_device_info(info);o.delete_device(dev)
            if selected is None:raise RuntimeError('Select the matching Orbbec serial number; multiple or mismatched devices were found.')
            self.dev=self.keep('device',selected[0]);info=self.keep('device_info',selected[1]);self.serial=serial
            self.info={k:getattr(o,'device_info_'+k)(info) for k in ('name','serial_number','firmware_version','usb_type')}
            if not serial:raise RuntimeError('Device has no serial; cannot bind factory calibration safely.')
            self.pipe=self.keep('pipeline',o.create_pipeline_with_device(self.dev))
            self.capabilities={}
            lists={}
            for sensor in (3,2):
                pl=self.keep('stream_profile_list',o.pipeline_get_stream_profile_list(self.pipe,sensor))
                lists[sensor]=pl
                self.capabilities[sensor]=self.read_stream_profiles(sensor,pl)
            if enumerate_only: return
            if choose_available:
                self.config.update(resolve_stream_modes(self.config,self.capabilities))
            cfg=self.keep('config',o.create_config())
            dw,dh=map(int,self.config.get('rgbd_mode','640x400').split('x'))
            fps=self.config.get('rgbd_fps',30)
            cw,ch=map(int,color_mode(self.config).split('x'))
            self.color_size=(cw,ch)
            self.native_depth=inspect_native or self.info['name']!='SV1301S_U3' or (dw,dh,cw,ch)!=(640,400,640,480)
            self.selected=[]
            for sensor,w,h in ((3,dw,dh),(2,cw,ch)):
                candidates=[item for item in self.capabilities[sensor] if item[:3]==(w,h,fps)]
                if not candidates:
                    raise RuntimeError(f'Driver does not report {w}×{h} @ {fps} fps for this stream.')
                preferred=11 if sensor==3 else 5
                _,_,_,format_id,index=min(candidates,key=lambda item:item[3]!=preferred)
                stream=o.stream_profile_list_get_profile(lists[sensor],index)
                try: o.config_enable_stream(cfg,stream)
                finally: o.delete_stream_profile(stream)
                self.selected.append(dict(sensor=sensor,width=w,height=h,fps=fps,format=format_id))
            # Keep the proven legacy D2C path for the original low profile. The
            # old SDK emits a mismatched aligned raster for some HD combinations.
            o.config_set_align_mode(cfg,0 if self.native_depth else 2);self.sync_supported=True
            try:o.pipeline_enable_frame_sync(self.pipe)
            except RuntimeError:self.sync_supported=False
            o.pipeline_start_with_config(self.pipe,cfg);self.started=True
            params = o.struct_dict(o.pipeline_get_camera_param(self.pipe))
            expected_depth = (dw, dh) if self.native_depth else (cw, ch)
            color_calibration = None
            if self.native_depth and (not _matches_intrinsics(params['rgbIntrinsic'],self.color_size)
                                      or not _matches_intrinsics(params['depthIntrinsic'],expected_depth)):
                try:
                    candidate = o.struct_dict(o.pipeline_get_camera_param_with_profile(self.pipe,cw,ch,dw,dh))
                except RuntimeError:
                    candidate = None
                if (candidate and _matches_intrinsics(candidate['rgbIntrinsic'],self.color_size)
                        and _matches_intrinsics(candidate['depthIntrinsic'],expected_depth)):
                    params = candidate
                else:
                    params, color_calibration = self.calibrate_native_color(params)
            intr = params['rgbIntrinsic']
            self.K = _camera_matrix(intr)
            actual_color = _intrinsic_size(intr)
            actual_depth = _intrinsic_size(params['depthIntrinsic'])
            if actual_color != self.color_size or actual_depth != expected_depth:
                raise RuntimeError(f'SDK calibration returned RGB {actual_color} and depth {actual_depth}; expected {self.color_size} and {expected_depth}')
            D = _distortion(params['rgbDistortion'])
            self.maps=cv2.initUndistortRectifyMap(self.K,D,np.eye(3),self.K,(cw,ch),cv2.CV_32FC1)
            self.document=dict(schema='orbbec_rgbd_v1',serial=serial,model=self.info['name'],firmware=self.info['firmware_version'],raster_wh=[cw,ch],depth_mode=[dw,dh],K=self.K.tolist(),sdk_parameters=params,raster_model='undistorted_color_pinhole',units='m',calibration_origin='device_factory',independent_accuracy_verified=False)
            self.projection = NativeDepthProjection(params, (dw,dh), self.color_size, self.K) if self.native_depth else None
            if self.native_depth:
                self.document['depth_alignment'] = 'native_depth_to_undistorted_color_zbuffer'
            if color_calibration:
                self.document['rgb_calibration'] = color_calibration
                self.document['calibration_origin'] = color_calibration['method']
            self.apply_color_controls()
            self.color_controls = self.read_color_controls()
            self.info.update(color_resolution=f'{cw}x{ch}', native_depth_resolution=f'{dw}x{dh}',
                             depth_alignment=self.document.get('depth_alignment', 'sdk_d2c'),
                             rgb_calibration=self.document.get('calibration_origin','device_factory'))
        except BaseException:self.close();raise

    def read_stream_profiles(self,sensor,profiles):
        o=self.o
        supported={8,11} if sensor==3 else {0,1,5,22,23,25}
        result=[]
        for index in range(o.stream_profile_list_count(profiles)):
            stream=o.stream_profile_list_get_profile(profiles,index)
            try:
                fmt=o.stream_profile_format(stream)
                if fmt in supported:
                    w=o.video_stream_profile_width(stream)
                    h=o.video_stream_profile_height(stream)
                    fps=o.video_stream_profile_fps(stream)
                    if w and h and 0<fps<=240: result.append((w,h,fps,fmt,index))
            finally:
                o.delete_stream_profile(stream)
        return result

    def calibrate_native_color(self, native):
        o = self.o
        profiles = self.keep('camera_param_list', o.device_get_calibration_camera_param_list(self.dev))
        if not profiles:
            raise RuntimeError('SDK returned no factory camera calibration')
        factory = None
        for index in range(o.camera_param_list_count(profiles)):
            candidate = o.struct_dict(o.camera_param_list_get_param(profiles,index))
            if _matches_intrinsics(candidate['rgbIntrinsic'], (640,480)):
                factory = candidate
                break
        if factory is None:
            raise RuntimeError('SDK returned no valid 640x480 factory RGB calibration')
        rgb = dict(factory['rgbIntrinsic'])
        distortion = factory['rgbDistortion']
        cw, ch = self.color_size
        evidence = {'method':'device_factory_rgb'}
        if (cw,ch) != (640,480):
            name='orbbec_mode_map_'+self.serial+'.json'
            if not self.serial.isalnum():
                raise RuntimeError('Invalid camera serial for high-resolution calibration lookup')
            path = _application_root()/'calibration'/name
            if not path.is_file():
                raise RuntimeError(f'RGB {cw}x{ch} needs mode-specific calibration for this device')
            mapping=json.loads(path.read_text(encoding='utf-8'))
            if (mapping.get('schema') != 'orbbec_rgb_raster_map_v1' or mapping.get('serial') != self.serial
                    or mapping.get('firmware') != self.info['firmware_version']
                    or mapping.get('verified_color_format') != self.selected[-1]['format']
                    or mapping.get('factory_rgb_intrinsic') != rgb
                    or mapping.get('factory_rgb_distortion') != distortion):
                raise RuntimeError('High-resolution calibration does not match this camera or input format')
            evidence = dict(mapping['modes'][f'{cw}x{ch}'],method='device_factory_and_measured_rgb_raster_transfer',
                            source_file=name, independent_accuracy_verified=False)
            sx,sy=evidence['scale_xy']
            ox,oy=evidence['offset_xy']
            if not np.isfinite([sx,sy,ox,oy]).all() or min(sx,sy)<=0:
                raise RuntimeError('Invalid measured RGB raster transfer')
            rgb.update(fx=rgb['fx']*sx, fy=rgb['fy']*sy, cx=rgb['cx']*sx+ox, cy=rgb['cy']*sy+oy,
                       width=cw,height=ch)
        params = dict(native, rgbIntrinsic=rgb, rgbDistortion=distortion)
        return params, evidence

    def read_color_controls(self):
        controls = {}
        for key, prop, getter in (
            ('auto', AUTO_EXPOSURE, self.o.device_get_bool_property),
            ('exposure', EXPOSURE, self.o.device_get_int_property),
            ('gain', GAIN, self.o.device_get_int_property),
        ):
            try:
                if self.o.device_is_property_supported(self.dev, prop, 1):
                    controls[key] = getter(self.dev, prop)
            except RuntimeError:
                pass
        return controls

    def apply_color_controls(self):
        mode = self.config.get('rgb_exposure_mode', 'device')
        if mode == 'device':
            return
        o = self.o
        if not o.device_is_property_supported(self.dev, AUTO_EXPOSURE, 3):
            raise RuntimeError('This device does not expose writable RGB automatic exposure')
        requested = {}
        if mode == 'manual':
            for key, prop in (('rgb_exposure', EXPOSURE), ('rgb_gain', GAIN)):
                value = self.config.get(key, -1)
                if value < 0:
                    continue
                if not o.device_is_property_supported(self.dev, prop, 3):
                    raise RuntimeError(f'This device does not expose writable {key}')
                limits = o.device_get_int_property_range(self.dev, prop)
                if not limits.min <= value <= limits.max or (value-limits.min) % max(1,limits.step):
                    raise RuntimeError(f'{key} must be {limits.min}–{limits.max}, step {max(1,limits.step)} (device units)')
                requested[prop] = value
        self.previous_controls[AUTO_EXPOSURE] = o.device_get_bool_property(self.dev, AUTO_EXPOSURE)
        for prop in requested:
            self.previous_controls[prop] = o.device_get_int_property(self.dev, prop)
        o.device_set_bool_property(self.dev, AUTO_EXPOSURE, mode == 'auto')
        for prop, value in requested.items():
            o.device_set_int_property(self.dev, prop, value)

    def keep(self,kind,p):self.refs.append((kind,p));return p
    def read(self,timeout_ms=1000):
        o=self.o;deadline=time.monotonic()+max(2.,timeout_ms/1000*3)
        while time.monotonic()<deadline:
            fs=o.pipeline_wait_for_frameset(self.pipe,timeout_ms)
            if not fs:continue
            d=c=None
            try:
                d=o.frameset_depth_frame(fs);c=o.frameset_color_frame(fs)
                if not d or not c:continue
                index=o.frame_index(d)
                if index==self.last_index:continue
                scale=o.depth_frame_get_value_scale(d)
                if not np.isfinite(scale) or not .001<=scale<=10:raise RuntimeError('Invalid depth value scale')
                raw_depth = o.frame_array(d).astype(np.float32) * (scale / 1000.)
                raw_color = o.frame_array(c)
                if raw_color is None or raw_color.shape[1::-1] != self.color_size:
                    raise RuntimeError(f'RGB frame dimensions do not match configured {self.color_size}')
                if self.projection is None and raw_color.shape[:2] != raw_depth.shape:
                    raise RuntimeError('SDK aligned depth and color dimensions do not match')
                im=cv2.remap(raw_color,*self.maps,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
                z=self.projection(raw_depth) if self.projection else cv2.remap(raw_depth,*self.maps,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT)
                z[~np.isfinite(z)|(z<.1)|(z>10)]=0
                dt=o.frame_system_time_stamp_us(d);ct=o.frame_system_time_stamp_us(c)
                skew=(dt-ct)/1000 if dt and ct else None
                # Host arrival is not exposure synchronization; reject grossly stale pairing.
                if skew is not None and abs(skew)>100:continue
                self.last_index=index;self.count+=1;ns=time.perf_counter_ns()
                return dict(bgr=im,bgr_raw=raw_color,depth_m=z,K=self.K.copy(),timestamp_ns=ns,depth_index=index,color_index=o.frame_index(c),pair_arrival_skew_ms=skew,hardware_sync_verified=False,sdk_sync_supported=self.sync_supported,source='orbbec',device_serial=self.serial)
            finally:
                if d:o.delete_frame(d)
                if c:o.delete_frame(c)
                o.delete_frame(fs)
        raise RuntimeError('No fresh RGB-D pair. Check USB, other camera apps and frame arrival skew.')
    def switch_color_controls(self, **controls):
        self.restore_color_controls()
        self.config.update(controls)
        try:
            self.apply_color_controls()
        except Exception:
            self.restore_color_controls()
            raise
        self.color_controls = self.read_color_controls()

    def restore_color_controls(self):
        o=self.o
        if self.previous_controls:
            try:
                if len(self.previous_controls) > 1:
                    o.device_set_bool_property(self.dev, AUTO_EXPOSURE, False)
                for prop in (EXPOSURE, GAIN):
                    if prop in self.previous_controls:
                        o.device_set_int_property(self.dev, prop, self.previous_controls[prop])
            except RuntimeError:
                import logging
                logging.exception('Could not restore RGB exposure or gain')
            finally:
                try:
                    o.device_set_bool_property(self.dev, AUTO_EXPOSURE, self.previous_controls[AUTO_EXPOSURE])
                except RuntimeError:
                    import logging
                    logging.exception('Could not restore RGB automatic exposure')
            self.previous_controls.clear()

    def close(self):
        o=self.o
        if self.started:
            self.restore_color_controls()
            try:o.pipeline_stop(self.pipe)
            except Exception:pass
            self.started=False
        for kind,p in reversed(self.refs):
            try:getattr(o,'delete_'+kind)(p)
            except Exception:pass
        self.refs=[]
