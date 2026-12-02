import threading
import time

import cv2
import numpy as np
from PySide6.QtCore import QThread, Signal, QTimer, Qt
from PySide6.QtWidgets import (QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QHBoxLayout,
                               QLabel, QLineEdit, QPushButton, QSlider, QStackedWidget, QVBoxLayout, QWidget)
from legacy_camera_dialog import CameraSetupPage as LegacyCameraSetupPage, txt
from widgets import CameraView, OptionSwitch
from storage import ROOT
from camera_setup import profile, calibration_digest
from rgbd import (AUTO_EXPOSURE, EXPOSURE, DepthPreview, OrbbecSource, calibration_file,
                  color_mode, preview_rgb, rgbd_profile, stream_choices, validate_controls)


class NumberField(QDoubleSpinBox):
    def __init__(self, low, high, step, value, *, device=False, suffix=''):
        super().__init__()
        self.device=device
        self.setFixedWidth(146)
        self.setDecimals(0 if device else 2)
        self.setSuffix(suffix)
        self.setKeyboardTracking(False)
        self.configure(low,high,step,value)

    def configure(self, low, high, step, value):
        self.setRange(-1 if self.device else low,high)
        self.setSingleStep(step)
        if self.device:
            self.setSpecialValueText(txt('默认','Default'))
        self.setValue(value if value<0 or value>=low else low)

    def value(self):
        value=super().value()
        return int(value) if self.device else value


class DepthLimitField(QWidget):
    valueChanged = Signal(float)

    def __init__(self, value):
        super().__init__()
        row=QHBoxLayout(self)
        row.setContentsMargins(0,0,0,0)
        row.setSpacing(10)
        self.slider=QSlider(Qt.Horizontal)
        self.slider.setRange(10,1000)
        self.slider.setMinimumWidth(100)
        self.edit=NumberField(.1,10,.01,value,suffix=' m')
        self.edit.setFixedWidth(92)
        self.slider.setValue(round(value*100))
        self.slider.valueChanged.connect(lambda number:self.edit.setValue(number/100))
        self.edit.valueChanged.connect(self._change)
        row.addWidget(self.slider,1)
        row.addWidget(self.edit)
        self.setMaximumWidth(330)

    def _change(self,value):
        self.slider.setValue(round(value*100))
        self.valueChanged.emit(value)

    def value(self):
        return self.edit.value()

    def constrain(self, low, high):
        self.slider.setRange(round(low*100),round(high*100))
        self.edit.setRange(low,high)


class RGBDModeProbe(QThread):
    result = Signal(object,str)

    def __init__(self, config, parent):
        super().__init__(parent)
        self.config=config

    def run(self):
        try:
            source=OrbbecSource(self.config,enumerate_only=True)
            try: self.result.emit(source.capabilities,'')
            finally: source.close()
        except Exception as error:
            self.result.emit(None,str(error))


def _brightness(source, stop, frames):
    gray = []
    for i in range(frames):
        if stop.is_set():
            raise InterruptedError
        frame = source.read(300)
        if i >= frames-3:
            image = frame['bgr_raw']
            h,w=image.shape[:2]
            region=image[h//5:h*4//5,w//5:w*4//5]
            gray.append(cv2.cvtColor(region[::3,::3],cv2.COLOR_BGR2GRAY))
    stack=np.stack(gray)
    median=float(np.median(stack))
    clipped=float((stack>=251).mean())
    motion=float(np.percentile(cv2.absdiff(gray[-1],gray[0]),90))
    return median,clipped,motion


def choose_color_controls(source, stop):
    effective = dict(rgb_exposure_mode='device',rgb_exposure=-1,rgb_gain=-1)
    o=source.o
    if o.device_is_property_supported(source.dev,AUTO_EXPOSURE,3):
        source.switch_color_controls(rgb_exposure_mode='auto',rgb_exposure=-1,rgb_gain=-1)
        effective['rgb_exposure_mode']='auto'
    brightness, clipped, motion = _brightness(source,stop,9)
    original=brightness
    target=int(source.config.get('rgb_detection_target',108))
    exposure=source.read_color_controls().get('exposure',0)
    def score(level,clip):
        return abs(level-target)+300*clip
    best=score(brightness,clipped)
    if (effective['rgb_exposure_mode']=='auto' and exposure>0 and
            abs(brightness-target)>14 and o.device_is_property_supported(source.dev,EXPOSURE,3)):
        limits=o.device_get_int_property_range(source.dev,EXPOSURE)
        step=max(limits.step,1)
        direction=1 if brightness<target else -1
        factors=(1.4,2.) if direction==1 else (.72,.5)
        tested=set()
        for factor in factors:
            if stop.is_set(): raise InterruptedError
            if direction==1 and motion>=11: break
            request=limits.min+int(np.clip(round((exposure*factor-limits.min)/step),0,
                            (limits.max-limits.min)//step))*step
            if request in tested or request==exposure: continue
            tested.add(request)
            try:
                source.switch_color_controls(rgb_exposure_mode='manual',rgb_exposure=request,rgb_gain=-1)
                level,clip,movement=_brightness(source,stop,10)
                actual=source.read_color_controls().get('exposure',request)
                merit=score(level,clip)
                if merit+4<best and clip<=max(.035,clipped+.01) and (direction<0 or movement<15):
                    best=merit
                    effective.update(rgb_exposure_mode='manual',rgb_exposure=request)
                    brightness=level
                if abs(level-target)<10 or (level-target)*direction>0: break
            except RuntimeError:
                break
        source.switch_color_controls(**effective)
    effective['rgb_preview']='adaptive'
    source.auto_report=dict(before=round(original),after=round(brightness),target=target,
                            effective=source.read_color_controls())
    return effective


class RGBDPreview(QThread):
    failed = Signal(str)

    def __init__(self, config, parent, automatic=False):
        super().__init__(parent)
        self.config=dict(config)
        self.automatic=automatic
        self.stop=threading.Event()
        self.lock=threading.Lock()
        self.latest=None
        self.source_info=None
        self.document=None
        self.recommendation=None

    def run(self):
        source=None
        try:
            source=OrbbecSource(self.config,choose_available=True)
            self.config=source.config
            self.capabilities=source.capabilities
            if self.automatic:
                self.recommendation=choose_color_controls(source,self.stop)
            ranges={}
            from rgbd import GAIN
            for key,prop in [('exposure',EXPOSURE),('gain',GAIN)]:
                if source.o.device_is_property_supported(source.dev,prop,3):
                    limits=source.o.device_get_int_property_range(source.dev,prop)
                    ranges[key]=(limits.min,limits.max,max(1,limits.step))
            start=time.perf_counter()
            last_control_poll=start
            controls=source.read_color_controls()
            count=0
            while not self.stop.is_set():
                frame=source.read()
                now=time.perf_counter()
                count+=1
                if now-last_control_poll>=1:
                    controls=source.read_color_controls()
                    last_control_poll=now
                with self.lock:
                    self.latest=frame,count/max(now-start,.001)
                    self.source_info=dict(source.info,rgb_controls=controls,control_ranges=ranges,auto_report=getattr(source,"auto_report",None))
                    self.document=source.document
        except InterruptedError:
            pass
        except Exception as error:
            self.failed.emit(str(error))
        finally:
            if source:
                source.close()


class CameraSetupPage(QWidget):
    applied=Signal(object)
    navigate_requested=Signal(str)

    def __init__(self,config,parent=None):
        super().__init__(parent)
        self.config=dict(config)
        self.can_access=lambda:True
        self.preview=self.verified=self.pending=None
        self.mode_probe=None
        self.capabilities=None
        self.save_on_ready=False
        self.depth_display=DepthPreview()
        layout=QVBoxLayout(self)
        layout.setContentsMargins(0,0,0,0)
        source_row=QHBoxLayout()
        source_row.addWidget(QLabel(txt('相机输入','Camera input')))
        self.source_combo=QComboBox()
        self.source_combo.addItem(txt('左右双目相机（拼接 UVC）','Stereo camera (packed UVC)'),'packed_uvc')
        self.source_combo.addItem(txt('彩色＋深度相机（Orbbec SDK）','RGB-D camera (Orbbec SDK)'),'orbbec')
        self.source_combo.setMinimumWidth(260)
        source_row.addWidget(self.source_combo)
        source_row.addStretch()
        layout.addLayout(source_row)

        self.stack=QStackedWidget()
        layout.addWidget(self.stack,1)
        legacy=dict(config,camera_source='packed_uvc')
        if config.get('camera_source')=='orbbec':
            legacy.update(calibration='',calibration_profile=None,calibration_sha256=None)
        self.legacy=LegacyCameraSetupPage(legacy,parent)
        self.legacy.can_access=lambda:self.can_access() and self.preview is None
        self.legacy.applied.connect(self.applied.emit)
        self.stack.addWidget(self.legacy)

        rgbd=QWidget()
        column=QVBoxLayout(rgbd)
        column.setContentsMargins(0,0,0,0)
        steps=QHBoxLayout()
        self.step_buttons=[]
        names=[('1 · 核对画面','1 · Preview'),('2 · 设置、保存与使用','2 · Settings and next steps'),
               ]
        for index,(zh,en) in enumerate(names):
            button=QPushButton(txt(zh,en))
            button.setCheckable(True)
            button.setMinimumHeight(36)
            button.clicked.connect(lambda _checked=False,n=index:self.set_step(n))
            steps.addWidget(button)
            self.step_buttons.append(button)
        steps.addStretch()
        from object_registration import StepHelp
        self.step_help=StepHelp()
        steps.addWidget(self.step_help)
        column.addLayout(steps)
        self.step_stack=QStackedWidget()
        column.addWidget(self.step_stack,1)
        self.restart_request=None
        self.reconfiguring=False
        self.restart_timer=QTimer(self)
        self.restart_timer.setSingleShot(True)
        self.restart_timer.timeout.connect(self.restart_changed)
        self.make_preview_step()
        self.make_settings_step()
        self.make_continue_step(self.step_stack.widget(1).layout())
        self.status=QLabel()
        self.status.setObjectName('muted')
        self.status.setWordWrap(True)
        column.addWidget(self.status)
        self.stack.addWidget(rgbd)
        index=int(config.get('camera_source')=='orbbec')
        self.source_combo.setCurrentIndex(index)
        self.stack.setCurrentIndex(index)
        self.source_combo.currentIndexChanged.connect(self.switch)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(50)
        self.set_step(0)
        self.update_controls()

    def step(self):
        page=QWidget()
        layout=QVBoxLayout(page)
        layout.setContentsMargins(0,8,0,0)
        layout.setSpacing(12)
        self.step_stack.addWidget(page)
        return layout

    def make_preview_step(self):
        box=self.step()
        actions=QHBoxLayout()
        self.auto_btn=QPushButton(txt('自动配置并预览','Auto configure and preview'))
        self.auto_btn.setObjectName('primary')
        self.auto_btn.clicked.connect(lambda:self.start_preview(automatic=True))
        actions.addWidget(self.auto_btn)
        self.preview_btn=QPushButton(txt('按当前设置预览','Preview current settings'))
        self.preview_btn.clicked.connect(self.toggle_preview)
        actions.addWidget(self.preview_btn)
        actions.addStretch()
        next_btn=QPushButton(txt('下一步','Next'))
        next_btn.clicked.connect(lambda:self.set_step(1))
        actions.addWidget(next_btn)
        box.addLayout(actions)
        row=QHBoxLayout()
        self.color=CameraView('RGB')
        self.depth=CameraView('Depth')
        self.depth.setToolTip(txt('黑色为缺测。较暗颜色可能来自近期深度。斜纹为台面估算。','Black is missing depth. Dim colors may use recent samples. Hatching marks tabletop estimates.'))
        for view, title in ((self.color,txt('彩色','Color')),(self.depth,txt('深度','Depth'))):
            view.setCursor(Qt.ArrowCursor)
            card=QFrame()
            card.setObjectName('card')
            panel=QVBoxLayout(card)
            panel.addWidget(QLabel(title))
            panel.addWidget(view,1)
            row.addWidget(card,1)
        box.addLayout(row,1)
        bottom=QHBoxLayout()
        self.export_btn=QPushButton(txt('导出点云','Export point cloud'))
        self.export_btn.clicked.connect(self.export_cloud)
        capture=QPushButton(txt('保存画质对照','Save RGB comparison'))
        capture.clicked.connect(self.save_quality)
        bottom.addWidget(self.export_btn)
        bottom.addWidget(capture)
        bottom.addStretch()
        box.addLayout(bottom)

    def combo(self,key,options,default=None):
        field=OptionSwitch(options)
        field.setCurrentIndex(max(0,field.findData(self.config.get(key,default))))
        return field

    def make_settings_step(self):
        box=self.step()
        panel=QFrame()
        panel.setObjectName('card')
        panel_box=QVBoxLayout(panel)
        self.summary=QLabel()
        self.summary.setWordWrap(True)
        panel_box.addWidget(self.summary)
        actions=QHBoxLayout()
        self.save_btn=QPushButton(txt('验证并保存','Verify and save'))
        self.save_btn.setObjectName('primary')
        self.save_btn.clicked.connect(self.save)
        actions.addWidget(self.save_btn)
        advanced=QPushButton(txt('高级设置','Advanced settings'))
        advanced.setCheckable(True)
        actions.addWidget(advanced)
        actions.addStretch()
        panel_box.addLayout(actions)
        advanced_panel=QWidget()
        self.advanced_panel=advanced_panel
        advanced_panel.hide()
        advanced.toggled.connect(advanced_panel.setVisible)
        grid=QHBoxLayout(advanced_panel)
        grid.setContentsMargins(0,8,0,0)
        capture=QFormLayout()
        display=QFormLayout()
        grid.addLayout(capture,1)
        grid.addLayout(display,1)
        self.resolution,self.fps,self.rgb_resolution=(QComboBox() for _ in range(3))
        for field in (self.resolution,self.fps,self.rgb_resolution):
            field.setMaximumWidth(180)
        self.query_modes_btn=QPushButton(txt('读取相机档位','Read camera modes'))
        self.query_modes_btn.clicked.connect(self.query_modes)
        actions.insertWidget(2,self.query_modes_btn)
        self.populate_stream_fields(self.config)
        self.exposure_mode=self.combo('rgb_exposure_mode',[(txt('设备当前设置','Device setting'),'device'),
                    (txt('自动','Auto'),'auto'),(txt('手动','Manual'),'manual')],'device')
        self.exposure=NumberField(0,10000,1,self.config.get('rgb_exposure',-1),device=True)
        self.gain=NumberField(0,255,1,self.config.get('rgb_gain',-1),device=True)
        self.detection_target=self.combo('rgb_detection_target',[(txt('保留高光','Protect highlights'),88),
                      (txt('均衡','Balanced'),108),(txt('暗部优先','Shadow priority'),128)],108)
        self.serial=QLineEdit(self.config.get('rgbd_serial',''))
        self.serial.setPlaceholderText(txt('留空自动选择唯一设备','Blank selects the only device'))
        for zh,en,field in [('原生深度','Native depth',self.resolution),('彩色分辨率','Color resolution',self.rgb_resolution),
                ('请求帧率','Requested FPS',self.fps),('曝光模式','Exposure mode',self.exposure_mode),
                ('曝光值','Exposure',self.exposure),('增益值','Gain',self.gain),('检测曝光目标','Detection exposure target',self.detection_target),('设备序列号','Device serial',self.serial)]:
            capture.addRow(txt(zh,en),field)
        self.rgb_preview=self.combo('rgb_preview',[(txt('自适应提亮','Adaptive brightness'),'adaptive'),(txt('原始色调','Unenhanced'),'raw'),(txt('提亮','Brighten'),'bright'),
                       (txt('提亮＋轻锐化','Brighten and sharpen'),'detail')],'bright')
        self.depth_preview=self.combo('depth_preview_mode',[(txt('自动范围','Auto range'),'auto'),
                         (txt('固定范围','Fixed range'),'fixed')],'auto')
        self.stability=self.combo('depth_preview_stability',[(txt('稳定预览','Stable preview'),'stable'),
                      (txt('台面补全','Fill tabletop'),'plane'),(txt('逐帧原样','Per-frame raw display'),'raw')],'stable')
        self.depth_near=DepthLimitField(self.config.get('depth_preview_min_m',.3))
        self.depth_far=DepthLimitField(self.config.get('depth_preview_max_m',1.2))
        self.depth_near.slider.setAccessibleName(txt('色标近端','Near limit'))
        self.depth_far.slider.setAccessibleName(txt('色标远端','Far limit'))
        self.depth_near.valueChanged.connect(self.update_depth_limits)
        self.depth_far.valueChanged.connect(self.update_depth_limits)
        self.update_depth_limits()
        for zh,en,field in [('彩色预览','Color preview',self.rgb_preview),('深度色阶','Depth colors',self.depth_preview),
                           ('色标近端','Near limit',self.depth_near),('色标远端','Far limit',self.depth_far),
                           ('深度显示','Depth stability',self.stability)]:
            display.addRow(txt(zh,en),field)
        self.stream_controls=(self.resolution,self.fps,self.rgb_resolution,self.exposure_mode,self.serial)
        for field in (*self.stream_controls,self.rgb_preview,self.depth_preview,self.stability,self.detection_target):
            if isinstance(field,OptionSwitch):
                field.currentIndexChanged.connect(self.update_controls)
        for field in (self.resolution,self.fps,self.rgb_resolution):
            field.currentIndexChanged.connect(self.change_mode)
        self.exposure_mode.currentIndexChanged.connect(self.stream_changed)
        for field in (self.exposure,self.gain):
            field.valueChanged.connect(self.stream_changed)
        self.serial.editingFinished.connect(self.serial_changed)
        panel_box.addWidget(advanced_panel)
        box.addWidget(panel)

    def make_continue_step(self,box):
        panel=QFrame()
        panel.setObjectName('card')
        card=QVBoxLayout(panel)
        self.saved_summary=QLabel()
        self.saved_summary.setWordWrap(True)
        card.addWidget(self.saved_summary)
        actions=QHBoxLayout()
        self.register_btn=QPushButton(txt('前往物体注册','Go to object registration'))
        self.register_btn.clicked.connect(lambda:self.navigate_requested.emit('objects'))
        self.monitor_btn=QPushButton(txt('前往监视','Go to Monitor'))
        self.monitor_btn.clicked.connect(lambda:self.navigate_requested.emit('monitor'))
        actions.addWidget(self.register_btn)
        actions.addWidget(self.monitor_btn)
        actions.addStretch()
        card.addLayout(actions)
        box.addWidget(panel)
        box.addStretch()

    def set_step(self,index):
        self.step_stack.setCurrentIndex(index)
        for i,button in enumerate(self.step_buttons):
            button.setChecked(i==index)
            button.setStyleSheet('border:none;padding:8px 12px;border-radius:6px;color:#245cb0;background:#e5eefc;'
                                 if i==index else 'border:none;padding:8px 12px;color:#61718a;background:transparent;')
        self.step_help.help_text=[
            txt('按选定档位评估检测曝光，另为观看调整亮度。','Auto config evaluates capture exposure and display brightness at the selected resolution.'),
            txt('验证并保存会核对新鲜深度。需要指定分辨率或手动调整时，展开高级设置。','Verify and save checks fresh depth. Advanced settings exposes manual controls.'),
            txt('使用黑圆时可直接进入监视。更换相机分辨率后的 FoundationPose 需要重新注册。','For circle tracking go to Monitor. A changed raster requires a new FoundationPose registration.')
        ][index]
        self.update_controls()

    def update_depth_limits(self,*_):
        self.depth_near.constrain(.1,self.depth_far.value()-.01)
        self.depth_far.constrain(self.depth_near.value()+.01,10)

    def update_controls(self):
        manual=self.exposure_mode.currentData()=='manual'
        self.exposure.setEnabled(manual)
        self.gain.setEnabled(manual)
        fixed=self.depth_preview.currentData()=='fixed'
        self.depth_near.setEnabled(fixed)
        self.depth_far.setEnabled(fixed)
        values=self.values()
        mode=self.exposure_mode.currentText()
        self.summary.setText(f"RGB {color_mode(values)}  ·  "
                             +txt('原生深度','Native depth')+f" {values['rgbd_mode']}  ·  {values['rgbd_fps']} fps  ·  "
                             +txt('曝光 ','Exposure ')+mode)
        saved=self.config.get('camera_source')=='orbbec' and bool(self.config.get('calibration_sha256'))
        self.saved_summary.setText(txt('相机参数已保存。','Camera parameters are saved.') if saved else
                                   txt('先在第二步验证并保存相机参数。','Verify and save the camera in Step 2.'))
        self.register_btn.setEnabled(saved)
        self.monitor_btn.setEnabled(saved)

    def switch(self,index):
        self.stop_preview()
        self.stack.setCurrentIndex(index)

    def values(self):
        return dict(self.config,camera_source='orbbec',rgbd_mode=self.resolution.currentData(),
                    rgbd_fps=self.fps.currentData(),rgbd_serial=self.serial.text().strip(),
                    rgbd_color=self.rgb_resolution.currentData(),rgb_preview=self.rgb_preview.currentData(),
                    rgb_exposure_mode=self.exposure_mode.currentData(),rgb_exposure=self.exposure.value(),
                    rgb_gain=self.gain.value(),depth_preview_mode=self.depth_preview.currentData(),
                    depth_preview_min_m=self.depth_near.value(),depth_preview_max_m=self.depth_far.value(),
                    depth_preview_stability=self.stability.currentData(),depth_preview_view='full',rgb_detection_target=self.detection_target.currentData())

    def apply_controls(self, values):
        keys={'rgbd_mode':self.resolution,'rgbd_fps':self.fps,'rgbd_color':self.rgb_resolution,
              'rgb_exposure_mode':self.exposure_mode,'rgb_preview':self.rgb_preview,'depth_preview_mode':self.depth_preview,
              'depth_preview_stability':self.stability}
        for key,field in keys.items():
            if key in values:
                field.setCurrentIndex(field.findData(values[key]))
        for key,field in [('rgb_exposure',self.exposure),('rgb_gain',self.gain)]:
            if key in values:
                field.setValue(values[key])

    def populate_stream_fields(self, values):
        depth,fps=values.get('rgbd_mode','640x400'),values.get('rgbd_fps',30)
        color=color_mode(values)
        if self.capabilities is None:
            options,rates,colors=[depth],[fps],[color]
        else:
            options,rates,colors,depth,fps=stream_choices(self.capabilities,depth,fps)
            if color not in colors: color=colors[0]
        for field,choices,value in [(self.resolution,options,depth),(self.fps,rates,fps),(self.rgb_resolution,colors,color)]:
            field.blockSignals(True)
            field.clear()
            for choice in choices: field.addItem(str(choice).replace('x','×'), choice)
            field.setCurrentIndex(field.findData(value))
            field.blockSignals(False)

    def change_mode(self,*args):
        self.populate_stream_fields(self.values())
        self.update_controls()
        self.stream_changed()

    def serial_changed(self):
        self.capabilities=None
        if not self.preview:
            self.populate_stream_fields(self.values())
        self.stream_changed()

    def query_modes(self):
        if self.preview or self.mode_probe or self.legacy.has_work() or not self.can_access():
            return
        self.mode_probe=RGBDModeProbe(self.values(),self)
        self.mode_probe.result.connect(self.modes_found)
        self.mode_probe.finished.connect(self.mode_probe_finished)
        self.set_stream_controls(False)
        self.mode_probe.start()

    def modes_found(self, capabilities, error):
        if error:
            self.status.setText(error)
            return
        try:
            stream_choices(capabilities)
        except RuntimeError as exc:
            self.status.setText(str(exc))
            return
        self.capabilities=capabilities
        self.populate_stream_fields(self.values())
        self.update_controls()
        self.status.setText(txt('已读取设备报告的档位。组合以预览验证为准。','Driver modes loaded. Verify the stream combination in preview.'))

    def mode_probe_finished(self):
        self.mode_probe.deleteLater()
        self.mode_probe=None
        self.set_stream_controls(True)

    def stream_changed(self,*args):
        if self.preview and not self.reconfiguring and not self.pending:
            self.verified=None
            self.restart_timer.start(350)

    def restart_changed(self):
        if self.preview and not self.pending:
            self.restart_request=False
            self.preview.stop.set()

    def toggle_preview(self):
        if self.preview:
            self.stop_preview()
        else:
            self.start_preview()

    def start_preview(self, automatic=False, save=False):
        if self.preview:
            if automatic:
                self.restart_timer.stop()
                self.restart_request=True
                self.preview.stop.set()
            return
        if not self.can_access() or self.legacy.has_work() or self.mode_probe:
            self.status.setText(txt('请先关闭监视中的相机预览。','Close the Monitor camera preview first.'))
            return
        values=self.values()
        try:
            rgbd_profile(values)
            validate_controls(values)
        except ValueError as error:
            self.status.setText(str(error))
            return
        self.verified=self.pending=None
        self.save_on_ready=save
        self.used_recommendation=False
        self.last_ns=0
        self.depth_display=DepthPreview()
        self.preview=RGBDPreview(values,self,automatic=automatic)
        self.preview.failed.connect(self.status.setText)
        self.preview.finished.connect(self.done)
        self.set_stream_controls(False)
        self.preview_btn.setText(txt('停止预览','Stop preview'))
        self.status.setText(txt('正在评估画面…','Checking camera view…') if automatic else
                            txt('正在打开相机…','Opening camera…'))
        self.preview.start()

    def set_stream_controls(self, enabled):
        for field in (self.source_combo,self.query_modes_btn):
            field.setEnabled(enabled)
        self.update_controls()

    def poll(self):
        if not self.preview or self.pending or self.restart_timer.isActive() or self.restart_request is not None:
            return
        with self.preview.lock:
            latest=self.preview.latest
            info=self.preview.source_info
            document=self.preview.document
        if latest is None:
            return
        if self.preview.recommendation and not self.used_recommendation:
            self.reconfiguring=True
            try: self.apply_controls(self.preview.recommendation)
            finally: self.reconfiguring=False
            self.used_recommendation=True
            self.update_controls()
        if not getattr(self.preview,'ranges_loaded',False):
            self.reconfiguring=True
            try:
                self.capabilities=self.preview.capabilities
                self.populate_stream_fields(self.preview.config)
                self.update_controls()
                for key,field in [('exposure',self.exposure),('gain',self.gain)]:
                    limits=info['control_ranges'].get(key)
                    if limits: field.configure(*limits,field.value())
            finally: self.reconfiguring=False
            self.preview.ranges_loaded=True
        frame,fps=latest
        values=self.values()
        try:
            validate_controls(values)
        except ValueError as error:
            self.status.setText(str(error))
            return
        depth=frame['depth_m']
        if self.step_stack.currentIndex()==0 and self.last_ns!=frame['timestamp_ns']:
            self.color.set_frame(preview_rgb(frame['bgr'],values['rgb_preview']))
            colored,limits,crop=self.depth_display.render(depth,frame['bgr'],frame['timestamp_ns'],values,frame['K'])
            self.depth.set_frame(colored,depth_range=limits,crop=crop)
            self.last_ns=frame['timestamp_ns']
        self.verified=dict(frame=frame,document=document,info=info,profile=profile(self.preview.config))
        coverage=float((depth>0).mean())
        flags=info.get('rgb_controls',{})
        exposure=flags.get('exposure')
        label=txt('自动：','Auto: ') if flags.get('auto') else txt('曝光：','Exposure: ')
        self.status.setText(f"{info['usb_type']}  ·  {fps:.0f} fps  ·  "
                            +txt('有效深度 ','Valid depth ')+f"{coverage:.0%}"
                            +('  ·  '+label+str(exposure) if exposure is not None else ''))
        auto=info.get('auto_report')
        if auto:
            self.status.setText(self.status.text()+'  ·  '+txt('检测灰度','Detection gray')+
                f" {auto['before']} → {auto['after']} / {auto['target']}  ·  "+txt('观看：自适应亮度','Display: adaptive brightness'))
        if values['depth_preview_stability']=='plane':
            self.status.setText(self.status.text()+'  ·  '+txt('斜纹为台面估算','Hatching marks tabletop estimates'))
        if self.save_on_ready and coverage>.01:
            self.commit_verified()

    def export_cloud(self):
        self.poll()
        if not self.verified or time.perf_counter_ns()-self.verified['frame']['timestamp_ns']>1_000_000_000:
            self.status.setText(txt('请先开启预览并等待新画面。','Open preview and wait for a fresh pair.'));return
        from rgbd_export import export_snapshot
        try:
            folder=export_snapshot(ROOT/'data/pointclouds',self.verified['frame'],self.verified['document']);self.status.setText(str(folder))
        except Exception as e:self.status.setText(str(e))

    def save_quality(self):
        self.poll()
        if not self.verified or time.perf_counter_ns()-self.verified['frame']['timestamp_ns']>1_000_000_000:
            self.status.setText(txt('请先开启预览并等待新画面。','Open preview and wait for a fresh pair.'))
            return
        import cv2
        from datetime import datetime
        from storage import write_json
        from uuid import uuid4
        frame = self.verified['frame']
        folder = ROOT/'data/rgb_quality'/(datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:6])
        try:
            folder.mkdir(parents=True)
            for name, image in [('raw',frame['bgr_raw']),('rectified',frame['bgr']),
                                ('preview',preview_rgb(frame['bgr'],self.rgb_preview.currentData()))]:
                ok, encoded = cv2.imencode('.png',image)
                if not ok:
                    raise OSError(f'Could not encode {name}')
                encoded.tofile(folder/f'rgb_{name}.png')
            write_json(folder/'settings.json',dict(device=self.verified['info'],preview=self.rgb_preview.currentData(),
                                                  timestamp_ns=frame['timestamp_ns']))
            self.status.setText(str(folder))
        except Exception as error:
            self.status.setText(str(error))


    def save(self):
        if not self.preview:
            self.start_preview(save=True)
            return
        self.poll()
        if self.restart_timer.isActive() or self.restart_request is not None:
            return
        if self.verified and (self.verified['frame']['depth_m']>0).mean()>.01:
            self.commit_verified()
        else:
            self.save_on_ready=True
            self.status.setText(txt('正在等待有效深度后保存。','Waiting for usable depth before saving.'))

    def commit_verified(self):
        if self.pending or not self.verified or time.perf_counter_ns()-self.verified['frame']['timestamp_ns']>1_000_000_000:
            return
        values=self.values()
        if profile(values)!=self.verified['profile']:
            self.status.setText(txt('设置已变化，请重新预览后保存。','Settings changed. Open a new preview before saving.'))
            return
        self.save_on_ready=False
        values['rgbd_serial']=self.verified['document']['serial']
        calibration=calibration_file(ROOT,self.verified['document'])
        values.update(calibration=str(calibration.relative_to(ROOT)),calibration_profile=profile(values),
                      calibration_sha256=calibration_digest(calibration),camera_actual=self.verified['info'])
        self.pending=values
        self.preview.stop.set()

    def done(self):
        self.preview.deleteLater()
        self.preview=None
        self.save_on_ready=False
        self.set_stream_controls(True)
        self.preview_btn.setText(txt('按当前设置预览','Preview current settings'))
        restart=self.restart_request
        self.restart_request=None
        if restart is not None:
            self.start_preview(automatic=restart)
        if self.pending:
            values=self.pending
            self.pending=None
            self.applied.emit(values)

    def mark_saved(self, config):
        self.config=dict(config)
        self.source_combo.setCurrentIndex(int(config.get('camera_source')=='orbbec'))
        if config.get('camera_source')=='orbbec':
            self.serial.setText(config.get('rgbd_serial',''))
            self.populate_stream_fields(config)
            self.apply_controls(config)
            self.status.setText(txt('已保存与当前档位匹配的参数。','Saved parameters for this stream.'))
            self.set_step(1)
        else:
            self.legacy.mark_saved(config)

    def has_work(self):
        return self.mode_probe is not None or self.preview is not None or self.legacy.has_work()

    def stop_preview(self):
        self.restart_timer.stop()
        self.restart_request=None
        self.save_on_ready=False
        if self.preview:
            self.preview.stop.set()
        self.legacy.stop_preview()

    def prepare_shutdown(self):
        self.pending=None
        self.stop_preview()
        return self.mode_probe is None and self.preview is None and self.legacy.prepare_shutdown()
