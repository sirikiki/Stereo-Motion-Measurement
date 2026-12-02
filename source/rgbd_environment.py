"""Depth-supported plane references using the RGB-D color coordinate frame."""
import copy,time,queue
import numpy as np
import cv2
from environment import EnvironmentWorker,MotionMonitor,fit_plane,plane_geometry,reference_rotation
from plane_patches import StableCandidates, polygon_overlap
from board_reference import detect, extend_board_grid
from rgbd import read_calibration,xyz_image
from i18n import tr

def anchor_checkerboard_overlay(plane, corners, shape, P):
    """Project the detected board grid along camera rays onto the fitted depth plane."""
    corners=np.asarray(corners,dtype=np.float32)
    support=cv2.convexHull(corners).reshape(-1,2)
    overlay=copy.deepcopy(plane)
    extend_board_grid(overlay,corners,np.ones(len(corners),dtype=bool),shape,P,P)
    if 'vertices_3d_m' not in overlay:
        raise ValueError(tr('无法将棋盘格与深度平面配准。'))
    overlay['depth_support_polygon']=support.tolist()
    overlay['quality'].update(pattern_inner=list(shape),overlay_method='observed_color_checkerboard')
    return overlay


class RGBDEnvironmentWorker(EnvironmentWorker):
    def submit_rgbd(self,frame):
        with self.condition:
            self.latest={k:v.copy() if isinstance(v,np.ndarray) else v for k,v in frame.items()};self.condition.notify()
    def run(self):
        try:
            p=read_calibration(self.parameter_file);K=np.asarray(p['K']);w,h=p['raster_wh'];P=np.c_[K,np.zeros(3)]
            stable=StableCandidates(P,P);self.monitor=MotionMonitor(K,(w,h),(w,h));options={};current=None;candidates=[];last_plane=None;last_stamp=0
            message=tr('选择水平或竖直；RGB-D使用真实深度拟合平面。')
            def emit():
                overlays=[dict(plane=v,color='#14996b') for v in self.planes.values()]+[dict(plane=v,color='#dc4b56') for v in candidates]
                self.updated.emit(dict(planes=copy.deepcopy(self.planes),selecting=self.selecting,overlays=copy.deepcopy(overlays),candidates=copy.deepcopy(candidates),snapshot=self.snapshot(),message=message))
            def make(mask,frame):
                z=frame['depth_m'];xyz=xyz_image(z,K);valid=mask&(z>=.25)&(z<=2.5);points=xyz[valid]
                if len(points)>5000:points=points[::int(np.ceil(len(points)/5000))]
                fit=fit_plane(points)
                if fit is None:raise ValueError(tr('当前区域有效深度不足或不是稳定平面。'))
                axis=np.array([0,-1,0]) if self.selecting=='horizontal' else np.array([0,0,-1])
                if fit['normal']@axis<0:fit['normal']*=-1
                if self.selecting=='horizontal' and abs(fit['normal']@axis)<.65:raise ValueError(tr('该面不像水平面，请检查类别。'))
                if self.selecting=='vertical' and abs(fit['normal'][1])>.65:raise ValueError(tr('该面不像竖直面，请检查类别。'))
                plane=plane_geometry(fit,points,P,P)
                if plane is None:raise ValueError(tr('平面支持区域太小，请扩大圈选。'))
                plane['quality'].update(source='device_rgbd',independent_accuracy_verified=False)
                return plane,xyz
            while not self.stop_event.is_set():
                dirty=False
                with self.condition:
                    if self.latest is not None:current=self.latest;self.latest=None
                while not self.commands.empty():
                    name,value=self.commands.get_nowait();dirty=True
                    if name=='page':self.page_active=bool(value)
                    elif name=='board_options':options=value;stable.reset();candidates=[]
                    elif name in ('board','mode','select'):
                        if self.lock_selection and value is not None:continue
                        if name=='board':self.board_mode=bool(value)
                        elif name=='mode':self.manual_mode=bool(value)
                        else:self.selecting=None if self.selecting==value else value
                        stable.reset();candidates=[]
                    elif name=='clear':self.planes={};self.selecting=None;candidates=[];self.monitor.reset();self.publish_snapshot()
                    elif name in ('confirm','manual'):
                        try:
                            if self.lock_selection or not self.selecting or current is None:raise ValueError(tr('请先选择基准类别并等待新画面。'))
                            if time.perf_counter_ns()-current['timestamp_ns']>1_000_000_000:raise ValueError(tr('画面已过期，请等待新画面。'))
                            if name=='confirm':
                                plane=next((v for v in candidates if v['id']==value['candidate_id']),None)
                                if plane is None or time.perf_counter()-last_stamp>1:raise ValueError(tr('候选已过期，请重新选择。'))
                                xyz=xyz_image(current['depth_m'],K)
                                support=np.zeros((h,w),np.uint8);cv2.fillPoly(support,[np.rint(plane.get('depth_support_polygon',plane['polygons'][0])).astype(np.int32)],1)
                                observed=xyz[(support>0)&np.isfinite(xyz).all(axis=2)]
                                if len(observed)<200:raise ValueError(tr('当前区域有效深度不足或不是稳定平面。'))
                                normal=np.asarray(plane['normal']);residual=abs(observed@normal+plane['offset_m'])
                                if np.mean(residual<.006)<.6:raise ValueError(tr('候选已过期，请重新选择。'))
                            else:
                                mask=np.zeros((h,w),np.uint8);pts=np.asarray(value['points'],np.int32)
                                if len(pts)<3:raise ValueError(tr('请圈选至少三个点。'))
                                measured=value.get('rgbd_frame',current)
                                if time.perf_counter_ns()-measured['timestamp_ns']>1_000_000_000:raise ValueError(tr('画面已过期，请等待新画面。'))
                                cv2.fillPoly(mask,[pts],1);plane,xyz=make(mask>0,measured)
                            proposed=dict(self.planes);proposed[self.selecting]=copy.deepcopy(plane);reference_rotation(proposed)
                            if not self.planes:self.monitor.anchor(cv2.cvtColor(current['bgr'],cv2.COLOR_BGR2GRAY),xyz)
                            self.planes=proposed;self.publish_snapshot();self.selecting=None;candidates=[];stable.reset();message=tr('基准已保存，遮挡不会清除。相机移动后请重新设置。')
                            if name=='manual':self.manual_result.emit(dict(ok=True,message=message))
                        except Exception as e:
                            message=str(e)
                            if name=='manual':self.manual_result.emit(dict(ok=False,message=message))
                if current is not None and (self.page_active or self.planes) and current['timestamp_ns']!=getattr(self,'processed_ns',0):
                    self.processed_ns=current['timestamp_ns'];gray=cv2.cvtColor(current['bgr'],cv2.COLOR_BGR2GRAY)
                    if self.planes:
                        motion=self.monitor.check(gray)
                        if motion.get('moved'):
                            self.planes={};self.publish_snapshot();self.monitor.reset();self.motion_detected.emit(dict(reason='camera_motion_confirmed',observed_frame_ns=current['timestamp_ns']));message=tr('相机移动已确认，环境基准已清除。')
                    if self.selecting and not self.manual_mode:
                        try:
                            mask=np.zeros((h,w),np.uint8);shape=None
                            if self.board_mode:
                                if options.get('invalid'):raise ValueError(tr('棋盘格参数输入无效。'))
                                cols,rows=options.get('cols',0),options.get('rows',0)
                                if bool(cols)!=bool(rows):raise ValueError(tr('请同时填写列数与行数，或同时留空。'))
                                found=detect(gray,(cols-1,rows-1) if cols and rows else None)
                                if found is None:raise ValueError(tr('未识别完整棋盘格。'))
                                corners,shape=found;cv2.fillConvexPoly(mask,cv2.convexHull(corners).astype(np.int32),1)
                            else:mask[int(.15*h):int(.85*h),int(.15*w):int(.85*w)]=1
                            plane,xyz=make(mask>0,current)
                            now=time.perf_counter()
                            ready=stable.update([plane],now)
                            if shape:
                                ready=[anchor_checkerboard_overlay(item,corners,shape,P) for item in ready
                                       if polygon_overlap(item,plane)>.5]
                            candidates=ready
                            if candidates:last_stamp=now
                            message=tr('移动鼠标预览，左键确认。') if candidates else tr('正在复核平面，请保持静止。')
                        except Exception as e:
                            ready=stable.update([],time.perf_counter())
                            candidates=[] if self.board_mode else ready
                            message=str(e)
                    dirty=True
                if dirty:emit()
                with self.condition:self.condition.wait(.18)
        except Exception as e:self.updated.emit(dict(planes={},selecting=None,overlays=[],candidates=[],snapshot=None,message=str(e)))
