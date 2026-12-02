"""Explicit CLI-only, camera-free packaged backend verification."""
import json,time,hashlib
from pathlib import Path
import cv2,numpy as np


def run(manifest):
    from fp_bridge import FPPipeline,Backend
    import threading
    m=json.loads(Path(manifest).read_text(encoding='utf-8'));out=Path(m['output']);out.mkdir(parents=True,exist_ok=True)
    result={'camera_opened':False,'frozen':__import__('sys').frozen if hasattr(__import__('sys'),'frozen') else False,'frames':[]}
    pipeline=None
    try:
        if m.get('probe_only'):
            backend=Backend(m.get('probe_config',{}),out/'probe',threading.Event(),mode='probe')
            result['probe']=backend.info;backend.close()
        else:
            pipeline=FPPipeline(m['config'],m['calibration'],out)
            deadline=time.monotonic()+180
            while pipeline.state=='FP loading' and time.monotonic()<deadline:
                if pipeline.error:raise RuntimeError(pipeline.error)
                time.sleep(.05)
            if pipeline.error:raise RuntimeError(pipeline.error)
            result['backend']=getattr(pipeline,'info',{})
            for i,item in enumerate(m['frames']):
                from fp_depth import read_image,split_packed
                raw=read_image(item['path']);views=list(split_packed(raw,m['config'].get('camera_layout','sbs'),m['config'].get('camera_swap',False)))
                if item.get('black_right'):views[1]=np.zeros_like(views[1])
                stamp=time.perf_counter_ns();pipeline.submit(views,stamp);frame=None;deadline=time.monotonic()+90
                while time.monotonic()<deadline:
                    if pipeline.error:raise RuntimeError(pipeline.error)
                    frame=pipeline.take()
                    if frame is not None:break
                    time.sleep(.01)
                if frame is None:raise TimeoutError('Frame inference timed out')
                stored={k:v for k,v in frame.items() if k not in ('raw_views','boxes','xyz')}
                stored['xyz']=frame['xyz'].tolist() if frame['xyz'] is not None else None;stored['label']=item.get('label','')
                result['frames'].append(stored)
                if item.get('expect_invalid') and frame['valid']:raise AssertionError('Accepted a known occluded/blank frame')
                if frame['valid']:
                    from fp_region import BOX_EDGES
                    from stereo_reconstruction import StereoGeometry
                    images=StereoGeometry(m['calibration']).rectify_views(views)
                    for image,box in zip(images,frame['boxes']):
                        pts=np.rint(box).astype(int)
                        for a,b in BOX_EDGES:cv2.line(image,tuple(pts[a]),tuple(pts[b]),(0,220,0),2)
                    cv2.imencode('.jpg',np.hstack(images))[1].tofile(out/f'frame_{i:04}.jpg')
                (out/'results.partial.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            if sum(f['valid'] for f in result['frames'])<m.get('minimum_valid',1):raise AssertionError('Insufficient valid test frames')
        result['passed']=True
    except Exception as error:
        result.update(passed=False,error=repr(error))
    finally:
        if pipeline:
            try:pipeline.close()
            except Exception as e:result.update(passed=False,shutdown_error=str(e))
        (out/'results.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    return 0 if result['passed'] else 1
