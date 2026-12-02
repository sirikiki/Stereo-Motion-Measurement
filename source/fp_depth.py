"""Independent, stateless pinhole stereo -> rectified left RGB / optical-Z.

No device API is used here. Invalid depth stays zero, never interpolated in time.
"""
from pathlib import Path
import hashlib
import sys
import time
import cv2
import numpy as np


import camera_setup


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_image(path, flags=cv2.IMREAD_COLOR):
    a = cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags)
    if a is None:
        raise ValueError('Cannot decode image: ' + str(path))
    return a


def write_image(path, a):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(path.suffix, a)
    if not ok:
        raise ValueError('Cannot encode image: ' + str(path))
    buf.tofile(path)


def load_calibration(path, expected_sha=None):
    if expected_sha and digest(path) != expected_sha:
        raise ValueError('Calibration SHA256 mismatch')
    with np.load(path, allow_pickle=False) as f:
        p = {k: f[k] for k in f.files}
    camera_setup.validate(p)
    return p


def split_packed(frame, layout='sbs', swap=False):
    if layout not in ('sbs', 'tb') or not isinstance(swap, bool):
        raise ValueError('Unsupported packed layout / eye order')
    frame = camera_setup.as_bgr(frame)
    axis = 1 if layout == 'sbs' else 0
    if frame.shape[axis] % 2:
        raise ValueError('Packed image cannot split equally')
    a, b = np.split(frame, 2, axis)
    return (b, a) if swap else (a, b)


class DepthEngine:
    def __init__(self, calibration, max_width=640, max_height=480,
                 zmin=.2, zmax=3., lr_limit=1., texture_min=2.5, enhance=False):
        self.p = {k: np.array(v, copy=True) for k, v in calibration.items()}
        camera_setup.validate(self.p)
        if not (160 <= max_width <= 4096 and 160 <= max_height <= 4096):
            raise ValueError('Analysis bounds must be 160..4096 pixels')
        if not (np.isfinite([zmin, zmax, lr_limit, texture_min]).all()
                and .001 <= zmin < zmax <= 65.535 and 0 < lr_limit <= 3
                and 0 <= texture_min <= 50):
            raise ValueError('Invalid depth / consistency / texture settings')
        w, h = map(int, self.p['image_size'])
        scale = min(1., max_width / w, max_height / h)
        self.size = (int(np.floor(w * scale)), int(np.floor(h * scale)))
        ow, oh = self.size
        self.K = self.p['P1'][:, :3].copy()
        self.K[0] *= ow / w
        self.K[1] *= oh / h
        self.baseline = float(-self.p['P2'][0, 3] / self.p['P2'][0, 0])
        self.fb = float(self.K[0, 0] * self.baseline)
        self.zmin, self.zmax = float(zmin), float(zmax)
        self.lr_limit, self.texture_min = lr_limit, texture_min
        self.enhance = bool(enhance)
        self.maps, self.map_valid = [], []
        for eye, r in [('left', 'R1'), ('right', 'R2')]:
            mx, my = cv2.initUndistortRectifyMap(self.p['K_' + eye], self.p['D_' + eye],
                                               self.p[r], self.K, self.size, cv2.CV_32FC1)
            self.maps.append((mx, my))
            self.map_valid.append(np.isfinite(mx) & np.isfinite(my) &
                                  (mx >= 0) & (mx < w - 1) & (my >= 0) & (my < h - 1))
            if not self.map_valid[-1].any():
                raise ValueError('Rectification has no in-bounds pixels; check calibration')
        # BOTH matchers lose a search-width border on opposite sides. Capping only
        # at image width can leave no mutually valid pixels on wide-baseline rigs.
        # Preserve >=64 central columns at zero disparity; report clipped near range.
        max_num = max(16, int((ow - 64) // 32 * 16))
        desired = int(np.ceil((self.fb / zmin + 2) / 16) * 16)
        self.num = min(max_num, max(16, desired))
        self.min_right = 1 - self.num
        params = dict(numDisparities=self.num, blockSize=5, P1=200, P2=800,
                      disp12MaxDiff=1, preFilterCap=31, uniquenessRatio=12,
                      speckleWindowSize=80, speckleRange=2,
                      mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        self.left_matcher = cv2.StereoSGBM_create(minDisparity=0, **params)
        self.right_matcher = cv2.StereoSGBM_create(minDisparity=self.min_right, **params)
        self.x, self.y = np.meshgrid(np.arange(ow, dtype=np.float32),
                                     np.arange(oh, dtype=np.float32))

    def metadata(self):
        return dict(raster_wh=list(self.size), K=self.K.tolist(), baseline_m=self.baseline,
                    requested_range_m=[self.zmin, self.zmax], disparity_count=self.num,
                    search_limited_near_m=self.fb / (self.num - 1),
                    range_clipped=self.fb / self.zmin > self.num - 1,
                    lr_limit_px=self.lr_limit, local_std_min=self.texture_min,
                    enhancement='CLAHE matcher inputs only' if self.enhance else 'none',
                    depth_units='m', depth_kind='rectified-left optical Z; invalid=0',
                    frame='X right, Y down, Z forward',
                    R_rectified_from_raw_left=self.p['R1'].tolist(),
                    temporal_history=False, hole_filling=False,
                    opencv=cv2.__version__, numpy=np.__version__)

    def process(self, left, right, roi_mask=None):
        start = time.perf_counter()
        wh = tuple(map(int, self.p['image_size']))
        for im in (left, right):
            if im.dtype != np.uint8 or im.ndim != 3 or im.shape[2] != 3 or im.shape[1::-1] != wh:
                raise ValueError('Decoded BGR per-eye size must equal calibration image_size')
        a, b = [cv2.remap(im, *maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
                for im, maps in zip((left, right), self.maps)]
        ga, gb = [cv2.cvtColor(im, cv2.COLOR_BGR2GRAY) for im in (a, b)]
        af, bf = ga, gb
        if self.enhance:
            clahe = cv2.createCLAHE(clipLimit=2., tileGridSize=(8, 8))
            af, bf = clahe.apply(ga), clahe.apply(gb)
        # SGBM excludes numDisparities whole columns even when a smaller disparity
        # has real support. Pad the search domain, then validate correspondences
        # strictly against the ORIGINAL image bounds and rectification maps.
        pad=self.num
        y0,y1=0,self.size[1]
        if roi_mask is not None:
            if roi_mask.shape!=ga.shape:raise ValueError('Depth ROI raster mismatch')
            yy=np.where(roi_mask>0)[0]
            if yy.size:y0=max(0,int(yy.min())-24);y1=min(self.size[1],int(yy.max())+25)
        ap=cv2.copyMakeBorder(af[y0:y1],0,0,pad,pad,cv2.BORDER_CONSTANT,value=0)
        bp=cv2.copyMakeBorder(bf[y0:y1],0,0,pad,pad,cv2.BORDER_CONSTANT,value=0)
        dl=np.zeros(ga.shape,np.float32);dr=np.full(ga.shape,self.min_right-1,np.float32)
        dl[y0:y1] = self.left_matcher.compute(ap, bp)[:,pad:pad+self.size[0]].astype(np.float32) / 16.
        dr[y0:y1] = self.right_matcher.compute(bp, ap)[:,pad:pad+self.size[0]].astype(np.float32) / 16.
        xr = self.x - dl
        # Bilinear right disparity lookup; both neighbouring samples must be valid.
        right_valid = ((dr > self.min_right - 1) & (dr < 0) & self.map_valid[1]).astype(np.float32)
        dr_at = cv2.remap(dr, xr, self.y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                          borderValue=self.min_right - 1)
        rv_at = cv2.remap(right_valid, xr, self.y, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        err = np.abs(dl + dr_at)
        original = ga.astype(np.float32)
        local_mean = cv2.boxFilter(original, -1, (7, 7))
        std = np.sqrt(np.maximum(0, cv2.boxFilter(original * original, -1, (7, 7)) - local_mean ** 2))
        depth = self.fb / np.maximum(dl, 1e-6)
        valid = (self.map_valid[0] & (dl > 0) & (xr >= 0) & (xr < self.size[0] - 1)
                 & (rv_at >= .999) & (err <= self.lr_limit)
                 & (std >= self.texture_min) & (depth >= self.zmin) & (depth <= self.zmax))
        depth = np.where(valid, depth, 0).astype(np.float32)
        values = depth[valid]
        stats = dict(valid_fraction=float(valid.mean()), valid_pixels=int(valid.sum()),
                     depth_p10_p50_p90_m=np.percentile(values, [10, 50, 90]).tolist() if values.size else None,
                     lr_median_px=float(np.median(err[valid])) if values.size else None,
                     mean_gray=float(ga[self.map_valid[0]].mean()),
                     dark_fraction=float((ga[self.map_valid[0]] < 30).mean()),
                     compute_ms=(time.perf_counter() - start) * 1000)
        return dict(rgb=cv2.cvtColor(a, cv2.COLOR_BGR2RGB), right_rgb=cv2.cvtColor(b, cv2.COLOR_BGR2RGB),
                    depth_m=depth, valid=valid, disparity=dl, lr_error=err,
                    K=self.K.copy(), stats=stats)


def export_frame(folder, frame_id, result):
    """Write the official reader's raster/units contract; NO object masks fabricated."""
    folder = Path(folder)
    z, rgb, K = result['depth_m'], result['rgb'], result['K']
    if z.shape != rgb.shape[:2] or K.shape != (3, 3):
        raise ValueError('RGB / depth / K mismatch')
    if not np.isfinite(z).all() or np.any(z < 0) or np.any(z > 65.535):
        raise ValueError('Depth outside unsigned-millimetre PNG range')
    mm = np.rint(z * 1000).astype(np.uint16)
    if np.any((z > 0) & (mm == 0)):
        raise ValueError('Positive depth would round to invalid zero')
    folder.mkdir(parents=True, exist_ok=True)
    kpath = folder / 'cam_K.txt'
    if kpath.exists() and not np.allclose(np.loadtxt(kpath), K, rtol=0, atol=1e-10):
        raise ValueError('Cannot mix intrinsics in one FP sequence')
    for sub in ('rgb', 'depth', 'valid_depth'):
        if (folder / sub / (frame_id + '.png')).exists():
            raise FileExistsError('Refusing to overwrite exported frame')
    np.savetxt(kpath, K, fmt='%.17g')
    write_image(folder / 'rgb' / (frame_id + '.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    write_image(folder / 'depth' / (frame_id + '.png'), mm)
    write_image(folder / 'valid_depth' / (frame_id + '.png'), (mm > 0).astype(np.uint8) * 255)
