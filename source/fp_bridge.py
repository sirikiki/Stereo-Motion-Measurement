"""Bounded asynchronous FP pipeline and optional configurable WSL backend."""
import hashlib,json,subprocess,threading,time,uuid,io,socket
import fp_transport
from pathlib import Path
import cv2
import numpy as np
from fp_depth import DepthEngine
from fp_region import RegionTracker,box_points
from fp_runtime import load_runtime,runtime_scripts,linux_path,registration_path


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Backend:
    def __init__(self,config,folder,stop,mode='run',runtime=None):
        self.folder=Path(folder);self.folder.mkdir(parents=True,exist_ok=True)
        self.stop=stop;self.closed=False;self.runtime=runtime or load_runtime();self.socket=None
        config=dict(config);config['transport_token']=uuid.uuid4().hex;self.token=config['transport_token']
        (self.folder/'config.json').write_text(json.dumps(config),encoding='utf-8')
        self.log=(self.folder/'backend.log').open('wb');self.process=None
        try:
            script=runtime_scripts()/'fp_launch.sh'
            if not script.is_file():raise FileNotFoundError('Missing FP backend files. Extract the entire application folder.')
            self.process=subprocess.Popen(['wsl.exe','-d',self.runtime['distribution'],'--exec','bash',linux_path(script),
                self.runtime['environment'],self.runtime['repository'],linux_path(self.folder),mode],
                stdout=self.log,stderr=subprocess.STDOUT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            path=self.wait('ready.json',45 if mode=='probe' else 180)
            self.info=json.loads(path.read_text(encoding='utf-8'))
            # WSL localhost forwarding is optional; keep the file protocol as fallback.
            if self.info.get('transport_port'):
                deadline=time.monotonic()+5
                while time.monotonic()<deadline and not self.stop.is_set():
                    candidate=None
                    try:
                        candidate=socket.create_connection(('127.0.0.1',self.info['transport_port']),timeout=.5)
                        candidate.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                        candidate.settimeout(.1);fp_transport.send(candidate,self.token.encode('ascii'))
                        if fp_transport.receive(candidate,self.stop,2)!=b'OK':raise ConnectionError('FP transport authentication failed')
                        self.socket=candidate;self.info.pop('transport_fallback_reason',None);break
                    except (OSError,TimeoutError,ConnectionError) as error:
                        self.info['transport_fallback_reason']=str(error)
                        if candidate is not None:candidate.close()
                        self.stop.wait(.15)
            self.info['transport']='local_socket' if self.socket else 'files'
        except BaseException:self.close();raise

    def wait(self,name,timeout):
        deadline=time.monotonic()+timeout
        while not (self.folder/name).exists():
            if self.stop.is_set():raise InterruptedError('FP cancelled')
            if (self.folder/'fatal.json').exists():
                error=json.loads((self.folder/'fatal.json').read_text())['error']
                raise RuntimeError(error.strip().splitlines()[-1]+' [details: '+str(self.folder/'backend.log')+']')
            if self.process.poll() is not None:raise RuntimeError('FP backend unavailable. Check WSL, runtime paths and NVIDIA driver. Log: '+str(self.folder/'backend.log'))
            if time.monotonic()>deadline:raise TimeoutError('FP backend timeout: '+name)
            self.stop.wait(.005)
        return self.folder/name

    def infer(self,packet,mask,ns):
        if self.socket is not None:
            data=io.BytesIO()
            np.savez(data,rgb=packet['rgb'],right_rgb=packet['right_rgb'],depth_m=packet['depth_m'],mask=mask,timestamp_ns=np.int64(ns),relocalize=np.bool_(packet.get('relocalize',False)), identity_hint=np.bool_(packet.get('identity_hint',False)))
            try:
                fp_transport.send(self.socket,data.getvalue())
                response = fp_transport.receive(self.socket,self.stop,60)
            except (OSError, TimeoutError) as error:
                # The backend closes the socket before its outer handler can write fatal.json.
                try:
                    self.process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    pass
                fatal = self.folder/'fatal.json'
                try:
                    lines=json.loads(fatal.read_text(encoding='utf-8'))['error'].strip().splitlines()
                    detail=next((line for line in reversed(lines) if line.startswith(('RuntimeError:','ValueError:','MemoryError:'))),lines[-1])
                except (OSError, ValueError, KeyError, IndexError):
                    detail = str(error)
                raise RuntimeError(f'{detail} [details: {self.folder/"backend.log"}]') from error
            with np.load(io.BytesIO(response),allow_pickle=False) as f:
                obj=json.loads(str(f['metadata']));surface=f['surface'].copy()
            if obj['timestamp_ns']!=ns or surface.shape!=packet['depth_m'].shape:raise ValueError('FP response/frame mismatch')
            return obj,surface
        response=self.folder/'response.json';response.unlink(missing_ok=True)
        with (self.folder/'request.tmp').open('wb') as f:
            np.savez(f,rgb=packet['rgb'],right_rgb=packet['right_rgb'],depth_m=packet['depth_m'],mask=mask,timestamp_ns=np.int64(ns),relocalize=np.bool_(packet.get('relocalize',False)), identity_hint=np.bool_(packet.get('identity_hint',False)))
        (self.folder/'request.tmp').replace(self.folder/'request.npz')
        obj=json.loads(self.wait('response.json',60).read_text(encoding='utf-8'))
        if obj['timestamp_ns']!=ns:raise RuntimeError('FP response/frame mismatch')
        surface=np.load(self.folder/'surface.npy',allow_pickle=False)
        if surface.shape!=packet['depth_m'].shape:raise ValueError('FP returned the wrong surface raster')
        response.unlink();return obj,surface

    def close(self):
        if self.closed:return
        self.closed=True;(self.folder/'stop').touch()
        if self.socket is not None:self.socket.close()
        if self.process is not None and self.process.poll() is None:
            try:self.process.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                # Kill only this process, not the WSL distribution or unrelated GPU jobs.
                pid_path=self.folder/'process.json'
                if pid_path.exists():
                    try:
                        pid=int(json.loads(pid_path.read_text())['pid'])
                        if pid>1:subprocess.run(['wsl.exe','-d',self.runtime['distribution'],'--exec','/bin/kill','-TERM',str(pid)],
                            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=3,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
                    except (ValueError,OSError,subprocess.TimeoutExpired):pass
                try:self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:self.process.terminate()
        self.log.close()


class FPPipeline:
    def __init__(self,config,calibration,root):
        self.config=dict(config);self.calibration=Path(calibration)
        self.stop=threading.Event();self.lock=threading.Lock();self.pending=None;self.result=None
        self.error=None;self.state='FP loading';self.last_submitted=0;self.info={};self.dropped_pending=0
        self.folder=Path(root)/'data/fp_runtime'/uuid.uuid4().hex
        self.thread=threading.Thread(target=self.run,name='foundationpose-pipeline',daemon=True);self.thread.start()

    def submit(self,views,ns):
        if ns<=self.last_submitted:return
        # At most 40 submissions/s. Latest-frame replacement still applies during inference.
        if ns-self.last_submitted<25_000_000:return
        self.last_submitted=int(ns)
        copied=([im.copy() for im in views],int(ns))
        with self.lock:
            self.dropped_pending+=int(self.pending is not None);self.pending=copied

    def take(self):
        with self.lock:result=self.result;self.result=None
        return result

    def run(self):
        backend=None
        try:
            registration=registration_path(self.config['fp_registration'])
            spec=json.loads((registration/'object.json').read_text(encoding='utf-8'))
            digest=sha(self.calibration)
            if spec['calibration_sha256']!=digest:raise ValueError('Calibration changed; freeze and register the object again.')
            if spec.get('camera_profile'):
                from camera_setup import profile
                if profile(spec['camera_profile'])!=profile(self.config):raise ValueError('Camera profile changed since registration.')
            with np.load(self.calibration,allow_pickle=False) as f:p={k:f[k] for k in f.files}
            depth=DepthEngine(p,zmin=self.config['depth_min_m'],zmax=self.config['depth_max_m'])
            with np.load(registration/'reference.npz',allow_pickle=False) as f:reference=f['rgb'];mask=f['mask']
            if reference.dtype!=np.uint8 or reference.shape!=(depth.size[1],depth.size[0],3) or mask.shape!=reference.shape[:2]:
                raise ValueError('Registration image/mask raster mismatch')
            region=RegionTracker(reference,mask)
            spec.update(model_linux=linux_path(spec['model']),K=depth.K.tolist(),raster_wh=list(depth.size),fb=depth.fb,zmin=depth.zmin,zmax=depth.zmax)
            backend=Backend(spec,self.folder,self.stop);self.info=backend.info
            self.state='FP ready / locating object'
            had_pose=False
            while not self.stop.is_set():
                with self.lock:item=self.pending;self.pending=None
                if item is None:self.stop.wait(.01);continue
                views,ns=item;stage_start=time.perf_counter();rgb=cv2.cvtColor(cv2.remap(views[0],*depth.maps[0],cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT),cv2.COLOR_BGR2RGB)
                region_start=time.perf_counter()
                previous_support=region.previous_mask.copy() if region.previous_mask is not None else None
                target=region.locate(rgb);region_ms=(time.perf_counter()-region_start)*1000
                if target is None:target=np.zeros(rgb.shape[:2],np.uint8)
                packet=depth.process(*views,roi_mask=target)
                # A SIFT fallback is not automatically a new object pose. Large displacement
                # still forces registration; nearby strongly supported recovery can refine
                # the existing pose, which remains subject to all geometry/depth checks.
                overlap=0.
                if previous_support is not None:
                    a,b=previous_support>0,target>0
                    overlap=np.count_nonzero(a&b)/max(1,np.count_nonzero(a|b))
                packet['relocalize']=False  # Same-object SIFT reacquisition alone is not a pose failure.
                # Keep the last completed quality state while inference is pending.
                # An internal recovery seed alone must never advertise valid tracking.
                ipc_start=time.perf_counter();result,surface=backend.infer(packet,target,ns);ipc_ms=(time.perf_counter()-ipc_start)*1000
                had_pose=bool(result.get('seed_available',result['valid']))
                metrics=result['metrics'];metrics['region_method']=region.method;metrics['region_inliers']=region.inliers;metrics['previous_region_iou']=float(overlap);metrics['requested_relocalization']=bool(packet['relocalize'])
                metrics['depth_compute_ms']=packet['stats']['compute_ms']
                metrics.update(region_compute_ms=region_ms,backend_roundtrip_ms=ipc_ms,queue_age_ms=(stage_start-ns/1e9)*1000)
                if result['valid']:
                    learn=metrics.get('silhouette_iou',0)>.6 and metrics.get('depth_residual_m',1)<.5*metrics.get('depth_tolerance_m',0)
                    region.accept(packet['rgb'],surface,observed=target,learn=learn)
                    pose=np.array(result['pose']);result['xyz']=(pose@np.r_[result['centre_model_m'],1.])[:3]
                    result['boxes']=[box_points(result['bounds'],pose,p[k]) for k in ('P1','P2')]
                    if any(b is None for b in result['boxes']):result.update(valid=False,xyz=None,boxes=[None,None],pose=None,reason='fp_box_projection_invalid')
                else:
                    # Current observed candidate can warm the next frame without retaining a pose.
                    supported=result['reason']=='WARMING' or result['reason'].startswith(('insufficient_target_depth','depth_support_spatially_concentrated'))
                    region.observe(packet['rgb'],target) if supported and target.any() else region.reset()
                    result['xyz']=None;result['boxes']=[None,None]
                result.update(raw_views=views,completed_ns=time.perf_counter_ns())
                result['input_age_s']=(result['completed_ns']-ns)/1e9
                self.state=result['reason']
                with self.lock:self.result=result
        except InterruptedError:pass
        except Exception as error:self.error=str(error);self.state='FP error: '+str(error)
        finally:
            if backend:backend.close()

    def close(self):
        self.stop.set();self.thread.join(7)
        if self.thread.is_alive():raise RuntimeError('FP is still shutting down; wait before starting a new session.')
