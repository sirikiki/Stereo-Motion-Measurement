"""Explicit finite CLI checks. Historical RGB-D replay is NOT a Gemini motion test."""
import json,time,hashlib
from pathlib import Path
import numpy as np
def run(manifest):
    from storage import ROOT
    m=json.loads(Path(manifest).read_text(encoding='utf-8'));out=Path(m['output']);out.mkdir(parents=True,exist_ok=True);result={'passed':False,'mode':m['mode'],'frames':[]};pipe=source=None
    try:
        if m['mode']=='live':
            from rgbd import OrbbecSource,read_calibration,canonical
            from storage import settings
            from camera_setup import require_calibration_binding
            c=settings();source=OrbbecSource(c);require_calibration_binding(c,ROOT/c['calibration'])
            assert canonical(read_calibration(ROOT/c['calibration']))==canonical(source.document)
            deadline=time.monotonic()+m.get('duration_s',4)
            while time.monotonic()<deadline:
                f=source.read();result['frames'].append({'ns':f['timestamp_ns'],'shape':list(f['depth_m'].shape),'valid_depth_fraction':float((f['depth_m']>0).mean()),'skew_ms':f['pair_arrival_skew_ms']})
            result.update(device=source.info,metric_binding_verified=True,depth_available=any(f['valid_depth_fraction']>0 for f in result['frames']))
            assert len(result['frames'])>20
        else:
            from rgbd_fp import RGBDFPPipeline
            pipe=RGBDFPPipeline(m['config'],m['calibration'],out);deadline=time.monotonic()+180
            while pipe.state=='FP loading' and time.monotonic()<deadline:
                if pipe.error:raise RuntimeError(pipe.error)
                time.sleep(.05)
            if pipe.error:raise RuntimeError(pipe.error)
            result['backend']=pipe.info
            for item in m['frames']:
                with np.load(item['path'],allow_pickle=False) as f:im=f['bgr'].copy();z=f['depth_m'].copy();K=f['K'].copy()
                if item.get('zero_depth'):z[:]=0
                if item.get('black_color'):im[:]=0
                stamp=time.perf_counter_ns();frame=dict(bgr=im,depth_m=z,K=K,timestamp_ns=stamp,depth_index=0,color_index=0,pair_arrival_skew_ms=None,hardware_sync_verified=False)
                pipe.submit_rgbd(frame);deadline=time.monotonic()+90;r=None
                while time.monotonic()<deadline:
                    if pipe.error:raise RuntimeError(pipe.error)
                    r=pipe.take()
                    if r is not None:break
                    time.sleep(.01)
                if r is None:raise TimeoutError('RGB-D network inference timeout')
                row={k:v for k,v in r.items() if k not in ('raw_views','boxes','xyz')};row['xyz']=r['xyz'].tolist() if r.get('xyz') is not None else None;row['label']=item.get('label','');result['frames'].append(row)
                if item.get('expect_invalid'):assert not r['valid'],'Accepted invalid RGB-D input'
                if r['valid']:
                    import cv2
                    from fp_region import BOX_EDGES
                    canvas=im.copy();box=np.rint(r['boxes'][0]).astype(int)
                    for a,b in BOX_EDGES:cv2.line(canvas,tuple(box[a]),tuple(box[b]),(0,220,0),2)
                    cv2.imencode('.png',canvas)[1].tofile(out/f'frame_{len(result["frames"]):03}.png')
                (out/'results.partial.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            assert sum(f['valid'] for f in result['frames'])>=m.get('minimum_valid',1),'Insufficient valid historical replay frames'
            result['limitation']='Historical stereo-derived depth replay through RGB-D adapter; not Gemini capture or dynamic accuracy validation'
        result['passed']=True
    except Exception as e:
        import traceback
        result.update(error=repr(e),traceback=traceback.format_exc())
    finally:
        if pipe:
            try:pipe.close()
            except Exception as e:result.update(passed=False,close_error=str(e))
        if source:source.close()
        (out/'results.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    return 0 if result['passed'] else 1
