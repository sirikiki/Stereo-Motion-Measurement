"""Qt adapter for genuine RGB-D observations and the existing session/trajectory pipeline."""
import json,logging,time
import numpy as np
from capture import CaptureWorker
from storage import ROOT,SessionWriter,write_json
from camera_setup import require_calibration_binding
from filtering import OneEuro
from marker_tracking import detect_black_circle
from rgbd import OrbbecSource,canonical,read_calibration,DepthPreview,preview_rgb,circle_point

class RGBDCaptureWorker(CaptureWorker):
    def run(self):
        source=writer=fp=None;session_start=0;good=total=0;last_publish=0;last_diag=0;environment_valid=True
        fp_fault = None
        measurement = {}
        depth_display = DepthPreview()
        try:
            source=OrbbecSource(self.config);self.camera_opened.emit();start=time.perf_counter();count=0
            cal=ROOT/self.config.get('calibration','')
            try:
                require_calibration_binding(self.config,cal)
                if canonical(read_calibration(cal))!=canonical(source.document):raise ValueError('Factory parameters/device differ from saved setup. Verify and save this camera again.')
                self.metric_ready=True;self.calibration_error=''
            except Exception as e:self.metric_ready=False;self.calibration_error=str(e)
            while not self.stop_event.is_set():
                while not self.commands.empty():
                    command=self.commands.get_nowait()
                    if isinstance(command,tuple) and command[0]=='invalidate_environment':
                        if writer:environment_valid=False;writer.append(('environment_event',dict(command[1],effective_ns=time.perf_counter_ns(),action='stop' if self.config.get('stop_on_camera_motion',True) else 'continue_raw')))
                        continue
                    if isinstance(command,tuple):
                        command,updated=command
                        if updated:self.config.update(updated)
                    if command=='start' and writer is None:
                        if not self.metric_ready:raise ValueError(self.calibration_error)
                        require_calibration_binding(self.config,cal)
                        fp_fault = None
                        measurement.clear()
                        if self.config.get('tracking_mode')=='fp':
                            from rgbd_fp import RGBDFPPipeline
                            fp=RGBDFPPipeline(self.config,cal,ROOT)
                        writer=SessionWriter(self.config,cal);self.path=writer.path
                        writer.report.update(camera_source='orbbec_rgbd',coordinate_frame='undistorted_color_camera_optical',timestamp_source='host pair read completion; NOT synchronized exposure',hardware_sync_verified=False,depth_units='m',device_info=source.info)
                        writer.report['rgb_capture_controls'] = dict(source.color_controls)
                        writer.report['position_reference']['absolute_definition']='color camera optical origin; device factory calibration, no surveyed ground truth'
                        filtering=OneEuro(gap_reset_s=2. if fp else None);self.phase_seconds=10 if fp else 5
                        session_start=time.perf_counter();good=total=0;environment_valid=True;self.opened.emit(str(self.path))
                    elif command=='stop' and writer:
                        if fp:fp.close();fp=None
                        writer.close();writer=None;fp_fault=None;measurement.clear();self.recording_stopped.emit(str(self.path))
                frame=source.read();ns=frame['timestamp_ns'];now=ns/1e9;count+=1
                if fp:
                    fp.submit_rgbd(frame)
                depth_view, depth_range, depth_crop = depth_display.render(frame['depth_m'],frame['bgr'],ns,self.config,frame['K'])
                views=[preview_rgb(frame['bgr'], self.config.get('rgb_preview','bright')), depth_view]
                frame['depth_display_range'] = depth_range
                detection=None;result=None;sample=None;pending=False
                empty_depth=not np.any(frame['depth_m']>0)
                if fp:
                    result=fp.take()
                    if fp.error:
                        fp_fault = str(fp.error)
                        logging.error('RGB-D FoundationPose: %s', fp_fault)
                        if writer:
                            writer.append(('fp_failure_event', dict(host_read_complete_ns=ns, error=fp_fault)))
                        try:
                            fp.close()
                        except Exception:
                            logging.exception('Failed to close FoundationPose after backend error')
                        fp = None
                        result = None
                    pending=fp is not None and result is None
                elif not fp_fault:
                    with self.lock:hint=self.hints[0]
                    detection=detect_black_circle(frame['bgr'],hint,None)
                    if detection:
                        with self.lock:self.hints[0]=detection['center']
                detections=[detection,None]
                if writer and self.config.get('record_video',False):
                    writer.save_image(f'rgbd_color_{ns}.png',frame['bgr'])
                    writer.append(('depth',f'rgbd_depth_{ns}.npy',frame['depth_m'].copy()))
                if writer and not pending:
                    if result:
                        stamp=result['timestamp_ns'];xyz=result.get('xyz') if result['valid'] else None;reason=result['reason']
                        if result['input_age_s']>2:xyz=None;reason='fp_result_too_old';result.update(valid=False,boxes=[None,None])
                        result['metrics']['result_age_at_capture_poll_ms']=(time.perf_counter_ns()-stamp)/1e6
                        measurement=dict(measurement_views=result['raw_views'],
                                         measurement_detections=[{'box':result['boxes'][0]} if result['valid'] and result['boxes'][0] is not None else None,None],
                                         measurement_ns=stamp,measurement_depth_range=result['depth_display_range'],
                                         measurement_depth_crop=result['depth_display_crop'])
                    elif fp_fault:
                        stamp, xyz, reason = ns, None, 'fp_backend_unavailable'
                    else:stamp=ns;xyz,quality=circle_point(detection,frame,self.config['depth_min_m'],self.config['depth_max_m']);reason=quality['reason']
                    label,elapsed,attempt='FREE',stamp/1e9-session_start,1
                    with self.lock:phase=self.phase
                    if phase and stamp/1e9>=phase[1]:
                        label,elapsed,attempt=phase[0],stamp/1e9-phase[1],phase[2]
                        if elapsed>self.phase_seconds:
                            with self.lock:self.phase=None
                            self.phase_finished.emit(label);label,elapsed,attempt='FREE',stamp/1e9-session_start,1
                    method='foundationpose_rgbd' if fp or fp_fault else 'black_circle_rgbd'
                    metrics=dict(result['metrics'] if result else {},pair_arrival_skew_ms=frame['pair_arrival_skew_ms'],hardware_sync_verified=False)
                    # A returned FP result carries the metadata of its own input pair.
                    if result:metrics.update(result.get('rgbd_metadata',{}))
                    writer.append(dict(host_read_complete_ns=stamp,phase=label,attempt=attempt,phase_elapsed_s=elapsed,valid=int(xyz is not None),environment_valid=int(environment_valid),x_m='' if xyz is None else xyz[0],y_m='' if xyz is None else xyz[1],z_m='' if xyz is None else xyz[2],reason=reason,tracking_method=method,fp_action=result['action'] if result else '',fp_pose_json=json.dumps(result['pose']) if result and xyz is not None else '',fp_input_age_s=result['input_age_s'] if result else '',fp_metrics_json=json.dumps(metrics),phase_required_s=self.phase_seconds))
                    total+=1;good+=int(xyz is not None)
                    sample=dict(t=stamp/1e9-session_start,xyz=np.full(3,np.nan) if xyz is None else xyz,filtered_xyz=filtering.step(stamp/1e9,np.full(3,np.nan) if xyz is None else xyz,xyz is not None),valid=xyz is not None,environment_valid=environment_valid,phase=label,attempt=attempt,reason=reason,tracking_method=method,phase_required_s=self.phase_seconds)
                    with self.lock:self.samples.append(sample)
                    if now-last_diag>2 and self.config.get('diagnostic_images',False):
                        # Store the current camera pair explicitly; never label it as an older FP input.
                        writer.save_image(f'rgbd_color_raw_{ns}.png',frame['bgr_raw'])
                        if not self.config.get('record_video',False):
                            writer.save_image(f'rgbd_color_{ns}.png',frame['bgr'])
                            writer.append(('depth',f'rgbd_depth_{ns}.npy',frame['depth_m'].copy()))
                        last_diag=now
                if now-last_publish>=1/30 or result:
                    packet=dict(depth_empty=empty_depth,camera_source='orbbec',tracking_mode='fp' if fp or fp_fault else 'circle',rgbd_frame=frame,raw_views=[frame['bgr'],depth_view],views=views,environment_views=[frame['bgr'],depth_view],depth_display_range=depth_range,depth_display_crop=depth_crop,environment_ns=ns,host_read_complete_ns=ns,metric_ready=self.metric_ready,calibration_error=self.calibration_error,detections=detections,sample=sample or dict(valid=False,reason='fp_processing' if pending else 'preview'),recording=writer is not None,capture_hz=count/max(now-start,.001),valid_hz=good/max(now-session_start,.001) if writer else 0,valid_ratio=good/max(1,total),fp_status=fp.state if fp else 'fp_backend_unavailable' if fp_fault else '',fp_backend_error=fp_fault,inference_pending=pending)
                    # Camera preview packets may replace one another before Qt polls.
                    # Keep the most recent FP packet and its clock on every publication.
                    packet.update(measurement)
                    with self.lock:self.packet=packet
                    last_publish=now
        except Exception as e:self.error=str(e)
        finally:
            if fp:
                try:fp.close()
                except Exception as e:self.error=self.error or str(e)
            if source:source.close()
            if writer:
                try:writer.close(self.error)
                except Exception as e:self.error=self.error or str(e)
            if self.error:self.failed.emit(self.error)
