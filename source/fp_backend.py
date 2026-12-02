"""FP process with cancellable requests and model-relative geometry checks."""
import sys,os,json,time,traceback,hashlib,logging,io,socket,hmac
import fp_transport
from pathlib import Path
import numpy as np


def write_json(path,value):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,allow_nan=False),encoding='utf-8');temp.replace(path)


def load_mesh(config):
    import trimesh
    model=Path(config['model_linux'])
    if hashlib.sha256(model.read_bytes()).hexdigest()!=config['model_sha256']:
        raise ValueError('Model changed since registration. Register again.')
    # Validate declared OBJ material/texture dependencies instead of silently using grey fallback materials.
    dependencies=[]
    if model.suffix.lower()=='.obj':
        import shlex
        for line in model.read_text(encoding='utf-8-sig',errors='replace').splitlines():
            if line.startswith('mtllib '):
                name=line[7:].strip().strip('"');mtl=model.parent/name
                if not mtl.is_file():raise ValueError('Missing OBJ material: '+name)
                dependencies.append(mtl)
                for item in mtl.read_text(encoding='utf-8-sig',errors='replace').splitlines():
                    if item.lstrip().startswith(('map_Kd ','map_Ka ')):
                        parts=shlex.split(item.strip(),posix=False);texture=mtl.parent/parts[-1].strip('"')
                        if not texture.is_file():raise ValueError('Missing model texture: '+str(texture.name))
                        dependencies.append(texture)
    mesh=trimesh.load(str(model),force='mesh',process=False)
    if not isinstance(mesh,trimesh.Trimesh) or len(mesh.faces)<4 or len(mesh.faces)>1_000_000:
        raise ValueError('Use a triangle mesh with 4..1,000,000 faces.')
    scale=float(config['scale_to_m'])
    if not np.isfinite(scale) or not 1e-6<=scale<=100:raise ValueError('Invalid model scale.')
    mesh.apply_scale(scale)
    if not np.isfinite(mesh.vertices).all() or np.any(mesh.extents<.001) or np.any(mesh.extents>3):
        raise ValueError('Model dimensions outside 1mm..3m: check units and model contents.')
    fingerprint=hashlib.sha256(mesh.vertices.tobytes()+mesh.faces.tobytes()).hexdigest()
    material=hashlib.sha256(b''.join(hashlib.sha256(p.read_bytes()).digest() for p in dependencies)).hexdigest()
    return mesh,dict(extents_m=mesh.extents.tolist(),bounds=mesh.bounds.tolist(),faces=len(mesh.faces),
        geometry_sha256=fingerprint,material_sha256=material,model_sha256=config['model_sha256'],
        has_texture=getattr(mesh.visual,'kind',None)=='texture')


def main(folder,repo,mode):
    folder=Path(folder);write_json(folder/'process.json',dict(pid=os.getpid()))
    config=json.loads((folder/'config.json').read_text(encoding='utf-8'))
    sys.path.insert(0,repo)
    import torch,cv2
    if not torch.cuda.is_available():raise RuntimeError('CUDA unavailable in the selected WSL runtime. Install a compatible NVIDIA/WSL driver and PyTorch CUDA environment.')
    torch.set_num_threads(4);cv2.setNumThreads(2)
    gpu=torch.cuda.get_device_properties(0)
    info=dict(gpu=gpu.name,gpu_memory_gib=gpu.total_memory/1024**3,torch=torch.__version__,mode=mode)
    if config.get('model_linux'):
        mesh,model_info=load_mesh(config);info.update(model_info)
    if mode=='probe':
        write_json(folder/'ready.json',info);return
    expected=config.get('material_sha256')
    if expected and expected!=info['material_sha256']:raise ValueError('Model texture/material changed. Inspect and register again.')
    if (folder/'stop').exists():return
    from estimater import FoundationPose,ScorePredictor,PoseRefinePredictor
    from Utils import nvdiffrast_render,set_seed
    import nvdiffrast.torch as dr
    from fp_quality import FramePacket,InputQualityGate,GateConfig,GuardedPoseSession
    set_seed(0)
    logging.getLogger().setLevel(logging.WARNING)
    bounds=mesh.bounds.copy();centre=bounds.mean(axis=0);diameter=float(np.linalg.norm(mesh.extents))
    glctx=dr.RasterizeCudaContext()
    est=FoundationPose(model_pts=mesh.vertices,model_normals=mesh.vertex_normals,mesh=mesh,
        scorer=ScorePredictor(),refiner=PoseRefinePredictor(),glctx=glctx,debug=0,debug_dir=str(folder/'debug'))
    K=np.array(config['K'],float);w,h=config['raster_wh']
    gate=InputQualityGate(K,config['calibration_sha256'],(w,h),GateConfig(input_source='rgbd' if config.get('input_source')=='rgbd' else 'stereo',zmin_m=config['zmin'],zmax_m=config['zmax'],max_gap_ns=5_000_000_000))
    guard=GuardedPoseSession(est,gate,track_iterations=int(config.get("track_iterations",2)))
    info.update(centre_model_m=centre.tolist(),real_network=True)
    listener=socket.socket();listener.bind(('127.0.0.1',0));listener.listen(1);listener.setblocking(False)
    info['transport_port']=listener.getsockname()[1];connection=None
    write_json(folder/'ready.json',info)
    last_activity=time.monotonic();error_streak=0
    trusted=None
    last_recovery_seed=None
    while not (folder/'stop').exists():
        if time.monotonic()-last_activity>300:break
        request=folder/'request.npz'
        if connection is None:
            try:
                candidate,_=listener.accept();candidate.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1);candidate.settimeout(.1)
                token=fp_transport.receive(candidate,timeout=2).decode('ascii')
                if not hmac.compare_digest(token,config.get('transport_token','')):candidate.close()
                else:fp_transport.send(candidate,b'OK');connection=candidate
            except BlockingIOError:pass
            except (OSError,ValueError,TimeoutError,ConnectionError):
                if 'candidate' in locals():candidate.close()
        if connection is not None:
            import select
            if not select.select([connection],[],[],.01)[0]:continue
            try:source=io.BytesIO(fp_transport.receive(connection,timeout=60))
            except ConnectionError:break
        elif request.exists():source=request
        else:time.sleep(.005);continue
        last_activity=time.monotonic()
        with np.load(source,allow_pickle=False) as f:
            rgb,right,depth,mask=[f[k].copy() for k in ('rgb','right_rgb','depth_m','mask')];ns=int(f['timestamp_ns']);relocalize=bool(f['relocalize']) if 'relocalize' in f else False
            identity_hint=bool(f['identity_hint']) if 'identity_hint' in f else False
        if connection is None:request.unlink()
        start=time.perf_counter()
        if relocalize:
            guard.invalidate()
            trusted=None
        # A current RGB-D surface observation initializes translation only.
        # This seed is never published: track + unchanged geometric checks are mandatory.
        motion_seed=False;translation_delta=None
        sample=(mask>0)&(depth>=config['zmin'])&(depth<=config['zmax'])
        anchor=None
        if sample.sum()>=128:
            yy,xx=np.where(sample);zz=depth[sample]
            anchor=np.array([np.median((xx-K[0,2])*zz/K[0,0]),np.median((yy-K[1,2])*zz/K[1,1]),np.median(zz)])
        if (not guard.needs_registration and anchor is not None and
            'last_anchor' in locals() and last_anchor is not None and
            0<ns-last_anchor_ns<1_000_000_000):
            delta=anchor-last_anchor
            if np.isfinite(delta).all() and max(.001,config.get('depth_noise_floor_m',.003) if config.get('input_source')=='rgbd' else anchor[2]**2/max(config.get('fb',1),1e-6))<np.linalg.norm(delta)<.25:
                translation_delta=delta
                motion_seed=True
        checkpoint=guard.checkpoint()
        recovery=None
        # Geometry and the RGB-D fit must verify the new observation before it
        # can become a measurement. A failed proposal falls through to the
        # normal full register path on a subsequent fresh observation.
        if (config.get('input_source')=='rgbd' and identity_hint and trusted is not None
                and guard.needs_registration and anchor is not None and gate.good_streak>=1):
            prior,prior_anchor=trusted
            age=ns-prior[2]
            delta=anchor-prior_anchor
            if (0<age<=3_000_000_000 and prior[2]!=last_recovery_seed
                    and np.all(np.isfinite(delta)) and np.linalg.norm(delta)<=.18 and abs(delta[2])<=.075):
                recovery=(torch.as_tensor(prior[0],device='cuda'),prior[1],prior[2])
                translation_delta=delta
                motion_seed=True
        result=guard.update(FramePacket(rgb,right,depth,K,mask,ns,config['calibration_sha256'],'object',True),
                            translation_delta=translation_delta,recovery_checkpoint=recovery)
        if recovery is not None and result['action']!='SKIP':
            last_recovery_seed=recovery[2]
        accepted=False;surface=np.zeros((h,w),np.uint8)
        reason=','.join(result['decision'].reasons) or result['decision'].status
        pose=result['pose'];metrics=dict(result['decision'].metrics);metrics['observed_depth_translation_seed']=motion_seed
        metrics['rgbd_recovery_proposal']=recovery is not None and result['action']!='SKIP'
        if result['pose_valid']:
            _,z,_=nvdiffrast_render(K=K,H=h,W=w,ob_in_cams=torch.tensor(pose,dtype=torch.float32,device='cuda')[None],glctx=glctx,mesh_tensors=est.mesh_tensors,extra={})
            zr=z[0].detach().cpu().numpy();visible=zr>0;observed=mask>0
            iou=np.count_nonzero(visible&observed)/max(1,np.count_nonzero(visible|observed))
            compare=visible&observed&(depth>=config['zmin'])&(depth<=config['zmax'])
            residual=float(np.median(np.abs(zr[compare]-depth[compare]))) if compare.sum() else None
            # Scale-aware coarse check; never advertise this as an accuracy bound.
            zmedian=float(np.median(depth[compare])) if compare.sum() else 0
            stereo_noise=config.get('depth_noise_floor_m',.003) if config.get('input_source')=='rgbd' else zmedian*zmedian/max(config.get('fb',1),1e-6)
            tolerance=min(.025,max(.003,.06*diameter,1.5*stereo_noise))
            front_fraction=float(np.mean(depth[compare]<zr[compare]-2*tolerance)) if compare.sum() else 1.
            camera_centre=(pose@np.r_[centre,1.])[:3]
            metrics.update(silhouette_iou=float(iou),surface_points=int(compare.sum()),depth_residual_m=residual,
                depth_tolerance_m=tolerance,occluder_fraction=front_fraction)
            accepted=(iou>=.35 and compare.sum()>=128 and residual is not None and residual<=tolerance
                and front_fraction<.4 and config['zmin']<=camera_centre[2]<=config['zmax'])
            if accepted:
                surface=visible.astype('uint8')*255;reason='fp_ok';last_anchor=anchor;last_anchor_ns=ns
            else:
                reason='fp_surface_geometry_rejected'
                # Retry from a previously validated seed for at most 0.5 s.
                # Never keep the rejected estimate or refresh the seed age.
                metrics['retained_validated_seed']=guard.reject_geometry(checkpoint,ns)
        if result.get('error'):reason=result['error'];error_streak+=1
        else:error_streak=0
        if error_streak>=3:raise RuntimeError('Three consecutive model errors: '+reason)
        torch.cuda.synchronize()
        if accepted and config.get('input_source')=='rgbd' and anchor is not None:
            # Keep the long-lived recovery snapshot on the host. Never retain
            # additional CUDA allocations across frames alongside Warp.
            seed=est.pose_last.detach().cpu().numpy().copy()
            trusted=((seed,pose.copy(),ns),anchor)
        duration=time.perf_counter()-start
        # Slow initial registration must not force an endless warm/register cycle.
        # Long subsequent gaps still trigger registration; all poses still face geometry/age checks.
        from dataclasses import replace
        gate.config=replace(gate.config,max_gap_ns=int(max(5.,duration+2.)*1e9))
        payload=dict(timestamp_ns=ns,valid=bool(accepted),reason=reason,action=result['action'],
            pose=pose.tolist() if accepted else None,metrics=metrics,model_ms=(time.perf_counter()-start)*1000,
            bounds=bounds.tolist(),centre_model_m=centre.tolist(),seed_available=not guard.needs_registration)
        if connection is not None:
            data=io.BytesIO();np.savez(data,metadata=json.dumps(payload,allow_nan=False),surface=surface)
            fp_transport.send(connection,data.getvalue());continue
        with (folder/'surface.tmp').open('wb') as f:np.save(f,surface,allow_pickle=False)
        (folder/'surface.tmp').replace(folder/'surface.npy');write_json(folder/'response.json',payload)


if __name__=='__main__':
    try:main(sys.argv[1],sys.argv[2],sys.argv[3] if len(sys.argv)>3 else 'run')
    except BaseException:
        write_json(Path(sys.argv[1])/'fatal.json',dict(error=traceback.format_exc()));raise
