"""Known-model registration, runtime inspection and a persistent local object library."""
import hashlib,json,uuid,threading,time
from pathlib import Path
import cv2
import numpy as np
from PySide6.QtCore import Qt,QPointF,QThread,Signal,QTimer
from PySide6.QtGui import QPainter,QPen,QColor,QPolygonF
from PySide6.QtWidgets import QWidget,QVBoxLayout,QHBoxLayout,QFormLayout,QLabel,QPushButton,QLineEdit,QComboBox,QFileDialog,QGroupBox,QStackedWidget,QToolTip
from widgets import CameraView
from i18n import tr
from storage import ROOT
from camera_setup import profile
from fp_runtime import load_runtime,save_runtime,linux_path


class StepHelp(QLabel):
    def __init__(self):
        super().__init__('?');self.setAlignment(Qt.AlignCenter);self.setFixedSize(30,30)
        self.setStyleSheet('border:1px solid #cbd8eb;border-radius:15px;color:#3274df;background:white;')
        self.help_text=''
    def enterEvent(self,event):
        QToolTip.showText(self.mapToGlobal(self.rect().bottomLeft()),self.help_text,self)
        super().enterEvent(event)
    def leaveEvent(self,event):
        QToolTip.hideText();super().leaveEvent(event)


class Probe(QThread):
    done=Signal(object)
    def __init__(self,config,folder):
        super().__init__();self.config=config;self.folder=folder;self.stop=threading.Event()
    def run(self):
        backend=None
        try:
            from fp_bridge import Backend
            backend=Backend(self.config,self.folder,self.stop,mode='probe')
            self.done.emit(dict(ok=True,info=backend.info))
        except Exception as e:self.done.emit(dict(ok=False,error=str(e)))
        finally:
            if backend:backend.close()


class OutlineView(CameraView):
    def __init__(self):
        super().__init__('Object');self.points=[];self.confirmed=False;self.editable=True;self.chosen.connect(self.add_point)
    def add_point(self,x,y):
        if self.editable and not self.confirmed:self.points.append((x,y));self.update()
    def paintEvent(self,event):
        super().paintEvent(event)
        if not self.points or self.frame is None:return
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing);p.setPen(QPen(QColor('#19b477' if self.confirmed else '#dc4b56'),2))
        s=self.frame_rect.width()/self.frame.width();p.drawPolygon(QPolygonF([QPointF(self.frame_rect.left()+x*s,self.frame_rect.top()+y*s) for x,y in self.points]))


def validate_outline(points):
    if len(points)<3:raise ValueError(tr('请先冻结画面并圈选物体。'))
    p=np.asarray(points,float)
    def cross(a,b,c):return float((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))
    for i in range(len(p)):
        for j in range(i+1,len(p)):
            if j==i+1 or (i==0 and j==len(p)-1):continue
            a,b=p[i],p[(i+1)%len(p)];c,d=p[j],p[(j+1)%len(p)]
            if cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0:
                raise ValueError(tr('轮廓线交叉，请按顺序沿物体边缘圈选。'))


class ObjectRegistration(QWidget):
    def __init__(self,window):
        super().__init__();self.window=window;self.snapshot=None;self.calibration_sha=None;self.snapshot_profile=None
        self.probe=None;self.inspected=None;self.pending_confirm=False;self.freeze_deadline=None;self.freeze_after_ns=0
        layout=QVBoxLayout(self);layout.setContentsMargins(22,18,22,18)
        title=QLabel(tr('物体注册 · FoundationPose（实验）'));title.setObjectName('pageTitle');layout.addWidget(title)
        subtitle=QLabel(tr('导入物体模型，圈选真实物体，然后跟踪它的三维位置。'));subtitle.setObjectName('muted');subtitle.setWordWrap(True);layout.addWidget(subtitle)
        steps=QHBoxLayout();self.step_buttons=[]
        for i,text in enumerate(['1 · 模型与环境','2 · 圈选物体','3 · 确认与跟踪']):
            btn=QPushButton(tr(text));btn.setCheckable(True);btn.clicked.connect(lambda checked=False,index=i:self.set_step(index))
            btn.setMinimumHeight(36);steps.addWidget(btn);self.step_buttons.append(btn)
        steps.addStretch();self.step_help=StepHelp();steps.addWidget(self.step_help);layout.addLayout(steps)
        self.step_stack=QStackedWidget();layout.addWidget(self.step_stack,1)
        self.step_layouts=[]
        for _ in range(3):
            page=QWidget();page.setStyleSheet('background:transparent;');v=QVBoxLayout(page);v.setContentsMargins(0,8,0,0)
            self.step_stack.addWidget(page);self.step_layouts.append(v)
        layout=self.step_layouts[0]
        row=QHBoxLayout();self.mode=QComboBox();self.mode.addItem(tr('黑圆检测'),'circle');self.mode.addItem(tr('FoundationPose 物体跟踪'),'fp')
        self.mode.setCurrentIndex(1 if window.config.get('tracking_mode')=='fp' else 0)
        row.addWidget(QLabel(tr('检测方式')));row.addWidget(self.mode)
        self.model=QLineEdit();self.model.setPlaceholderText('OBJ / PLY / GLB');row.addWidget(self.model,1)
        self.browse_btn=QPushButton(tr('选择模型'));self.browse_btn.clicked.connect(self.browse);row.addWidget(self.browse_btn)
        self.units=QComboBox()
        for title,scale in [('模型单位：米',1.),('模型单位：毫米',.001),('模型单位：厘米',.01)]:self.units.addItem(tr(title),scale)
        row.addWidget(self.units);layout.addLayout(row)
        library=QHBoxLayout();self.library=QComboBox();library.addWidget(QLabel(tr('已保存物体')));library.addWidget(self.library,1)
        self.load_btn=QPushButton(tr('载入注册'));self.load_btn.clicked.connect(self.load_selected);library.addWidget(self.load_btn)
        self.probe_btn=QPushButton(tr('检查环境与模型'));self.probe_btn.clicked.connect(self.inspect);library.addWidget(self.probe_btn)
        advanced=QPushButton(tr('FP 环境设置'));library.addWidget(advanced);layout.addLayout(library)
        self.runtime_box=QGroupBox(tr('现有 WSL / CUDA 环境'));form=QFormLayout(self.runtime_box)
        try:runtime=load_runtime()
        except (ValueError,OSError):
            from fp_runtime import DEFAULT_RUNTIME
            runtime=dict(DEFAULT_RUNTIME)
        self.runtime_fields={}
        for key,title in [('distribution','WSL 发行版'),('environment','Python 环境目录'),('repository','FoundationPose 目录')]:
            edit=QLineEdit(runtime[key]);form.addRow(tr(title),edit);self.runtime_fields[key]=edit
        self.runtime_box.hide();advanced.clicked.connect(lambda:self.runtime_box.setVisible(not self.runtime_box.isVisible()));layout.addWidget(self.runtime_box)
        self.dimensions=QLabel(tr('模型尺寸尚未检查。贴图应与 OBJ / MTL 一起保留。'));self.dimensions.setWordWrap(True);layout.addWidget(self.dimensions)
        from model_preview import ModelPreview
        self.model_preview=ModelPreview(self);layout.addWidget(self.model_preview,1)
        self.model.textChanged.connect(self.model_preview.request)
        layout=self.step_layouts[1]
        self.view=OutlineView();layout.addWidget(self.view,1)
        actions=QHBoxLayout();self.edit_buttons=[]
        for title,callback in [('冻结当前画面',self.freeze),('撤销一点',self.undo),('清除轮廓',self.clear),('下一步：确认注册',lambda:self.set_step(2))]:
            b=QPushButton(tr(title));b.clicked.connect(callback);actions.addWidget(b);self.edit_buttons.append(b)
        actions.addStretch();layout.addLayout(actions)
        layout=self.step_layouts[2]
        self.confirm_card=QWidget();card=QVBoxLayout(self.confirm_card);card.setContentsMargins(0,12,0,12);card.setSpacing(16)
        layout.addWidget(self.confirm_card,1)
        self.confirm_summary=QLabel();self.confirm_summary.setWordWrap(True);card.addWidget(self.confirm_summary)
        self.confirm_view=OutlineView();self.confirm_view.editable=False;self.confirm_view.setMinimumHeight(160);card.addWidget(self.confirm_view,1)
        bottom=QHBoxLayout();self.display_options=QHBoxLayout();bottom.addLayout(self.display_options);bottom.addStretch()
        self.confirm_btn=QPushButton(tr('确认注册'));self.confirm_btn.clicked.connect(self.confirm);bottom.addWidget(self.confirm_btn)
        self.monitor_btn=QPushButton(tr('前往监视并开始检测'));self.monitor_btn.clicked.connect(self.start_tracking);bottom.addWidget(self.monitor_btn);card.addLayout(bottom)
        self.status=QLabel('');self.status.setWordWrap(True);self.layout().addWidget(self.status)
        self.set_step(0)
        self.mode.currentIndexChanged.connect(self.mode_changed);self.model.textChanged.connect(self.invalidate);self.units.currentIndexChanged.connect(self.invalidate)
        self.refresh_library();self.refresh_timer=QTimer(self);self.refresh_timer.timeout.connect(self.refresh_enabled);self.refresh_timer.start(400)

    def set_step(self,index):
        self.step_stack.setCurrentIndex(index)
        for i,btn in enumerate(self.step_buttons):
            btn.setChecked(i==index);btn.setStyleSheet('border:none;padding:8px 12px;border-radius:6px;color:#245cb0;background:#e5eefc;' if i==index else 'border:none;padding:8px 12px;color:#61718a;background:transparent;')
        tips=[
            '选择与实物匹配的模型，核对模型单位，再点击检查环境与模型。OBJ、MTL 和贴图需保留在一起。FP 需要 NVIDIA CUDA 和已安装的 WSL 推理环境；这一步无需开启相机。已有注册可直接载入。',
            '先在相机配置中启用匹配的标定。让物体静止，点击冻结当前画面；相机未开启时会自动开启并等待新画面。只沿整个物体的最外轮廓按顺序点击一圈；不要逐个面圈选，不要点击内部棱角，排除手与支撑物。可以撤销一点或清除重画，然后进入第3步。',
            '核对模型尺寸和圈选结果，点击确认注册。绿色轮廓仅表示注册已保存，不表示已经跟踪。随后点击前往监视并开始检测。首次定位需要等待；XYZ 为模型包围框中心。快速运动、遮挡和未见过的面仍可能丢失，重新可见后尝试恢复。'
        ]
        self.step_help.help_text=tr(tips[index])
        if index==2:
            if self.snapshot is not None:self.confirm_view.set_frame(self.snapshot)
            self.confirm_view.points=list(self.view.points);self.confirm_view.confirmed=self.view.confirmed;self.confirm_view.update()
        if index==2:self.confirm_summary.setText(self.dimensions.text()+'\n'+tr('轮廓点数：')+str(len(self.view.points))+'\n'+tr('确认后可进入监视开始检测。'))
    def start_tracking(self):
        if not self.window.config.get('fp_registration'):
            self.status.setText(tr('请先确认注册。'));return
        self.mode.setCurrentIndex(1);self.window.config['tracking_mode']='fp';self.window.start_capture()

    def idle(self):return not (self.window.detecting or self.window.pending_start or self.window.stopping_record)
    def refresh_enabled(self):
        self.poll_freeze()
        enabled=self.idle() and not (self.probe and self.probe.isRunning())
        if enabled and self.view.confirmed and self.snapshot_profile and profile(self.window.config)!=self.snapshot_profile:
            self.clear();self.status.setText(tr('相机配置或标定已改变，请重新冻结画面并圈选。'))
        self.view.editable=enabled
        for w in [self.model,self.units,self.mode,self.browse_btn,self.library,self.load_btn,self.probe_btn,*self.edit_buttons,self.confirm_btn,*self.runtime_fields.values()]:w.setEnabled(enabled)
    def mode_changed(self):
        if self.idle():self.window.config['tracking_mode']=self.mode.currentData()
    def invalidate(self,*args):
        if not self.idle():return
        self.inspected=None;self.pending_confirm=False;self.window.config['fp_registration']='';self.view.confirmed=False;self.view.update()
    def browse(self):
        if not self.idle():return
        path,_=QFileDialog.getOpenFileName(self,tr('选择模型'),'', 'Models (*.obj *.ply *.glb)')
        if path:self.model.setText(path)
    def inspect(self):
        if not self.idle() or (self.probe and self.probe.isRunning()):return
        try:
            save_runtime({key:w.text().strip() for key,w in self.runtime_fields.items()})
            config={};path=Path(self.model.text())
            if self.model.text():
                if not path.is_file():raise ValueError(tr('请选择有效模型文件。'))
                config=dict(model_linux=linux_path(path),model_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),scale_to_m=self.units.currentData())
            self.probe_token=(self.model.text(),self.units.currentData(),config.get('model_sha256'))
            self.probe=Probe(config,ROOT/'data/fp_checks'/uuid.uuid4().hex);self.probe.done.connect(self.inspection_done)
            self.probe.start();self.status.setText(tr('正在检查 GPU、运行环境与模型尺寸…'));self.refresh_enabled()
        except Exception as e:self.pending_confirm=False;self.status.setText(str(e))
    def inspection_done(self,result):
        if result['ok']:
            info=result['info'];self.inspected=dict(token=self.probe_token,info=info)
            dims=info.get('extents_m')
            self.dimensions.setText((tr('模型外形尺寸（毫米）：')+' × '.join(f'{x*1000:.2f}' for x in dims)+'  ·  ' if dims else '')+info['gpu'])
            self.status.setText(tr('环境检查通过。请确认显示的尺寸与实物一致。'))
            if self.pending_confirm:self.pending_confirm=False;self.save_registration()
        else:self.inspected=None;self.pending_confirm=False;self.status.setText(result['error'])
    def freeze(self):
        if not self.idle():return
        if not self.window.worker:
            self.freeze_after_ns=time.perf_counter_ns()
            if self.window.open_camera():
                self.freeze_deadline=time.monotonic()+15
                self.status.setText(tr('正在开启相机，收到有效新画面后自动冻结…'))
            return
        try:
            packet=self.window.last_packet
            if not self.window.worker or not packet or not packet.get('metric_ready'):raise ValueError(tr('请先开启相机并完成有效标定。'))
            if time.perf_counter_ns()-packet.get('environment_ns',packet['host_read_complete_ns'])>1_000_000_000:raise ValueError(tr('当前画面过期，请等待新画面。'))
            from rgbd import is_rgbd
            if is_rgbd(self.window.config):
                frame=packet.get('rgbd_frame')
                if frame is None:raise ValueError('Fresh RGB-D frame is required.')
                self.snapshot=frame['bgr'].copy()
            else:
                from fp_depth import DepthEngine
                with np.load(ROOT/self.window.config['calibration'],allow_pickle=False) as f:params={k:f[k] for k in f.files}
                engine=DepthEngine(params)
                if packet.get('raw_views') is None:raise ValueError('Fresh raw stereo frame is required. Reopen preview.')
                self.snapshot=cv2.remap(packet['raw_views'][0],*engine.maps[0],cv2.INTER_LINEAR)
            self.calibration_sha=hashlib.sha256((ROOT/self.window.config['calibration']).read_bytes()).hexdigest()
            self.snapshot_profile=profile(self.window.config);self.clear();self.view.set_frame(self.snapshot)
            self.status.setText(tr('画面已冻结：沿物体外轮廓点击至少三个点，排除手和支撑物，再确认。'))
        except Exception as e:self.status.setText(str(e))
    def poll_freeze(self):
        if self.freeze_deadline is None:return
        if not self.idle() or self.window.camera_closing:
            self.freeze_deadline=None;return
        packet=self.window.last_packet
        if packet and packet.get('host_read_complete_ns',0)>self.freeze_after_ns:
            self.freeze_deadline=None;self.freeze();return
        if time.monotonic()>self.freeze_deadline or not self.window.worker:
            self.freeze_deadline=None;self.status.setText(tr('未能获得新画面，请检查相机连接与标定后重试。'))
    def undo(self):
        if not self.idle():return
        self.window.config['fp_registration']='';self.view.confirmed=False
        if self.view.points:self.view.points.pop()
        self.view.update()
    def clear(self):
        if not self.idle():return
        self.window.config['fp_registration']='';self.view.confirmed=False;self.view.points=[];self.view.update()
    def confirm(self):
        if not self.idle():return
        try:
            if self.snapshot is None:raise ValueError(tr('请先冻结画面并圈选物体。'))
            validate_outline(self.view.points)
            token=(self.model.text(),self.units.currentData(),hashlib.sha256(Path(self.model.text()).read_bytes()).hexdigest())
            if not self.inspected or self.inspected['token']!=token:
                self.pending_confirm=True;self.inspect();return
            self.save_registration()
        except Exception as e:self.status.setText(str(e))
    def save_registration(self):
        try:
            if not self.idle():return
            if profile(self.window.config)!=self.snapshot_profile or hashlib.sha256((ROOT/self.window.config['calibration']).read_bytes()).hexdigest()!=self.calibration_sha:
                raise ValueError(tr('相机配置或标定已改变，请重新冻结画面并圈选。'))
            validate_outline(self.view.points);mask=np.zeros(self.snapshot.shape[:2],np.uint8);cv2.fillPoly(mask,[np.array(self.view.points,np.int32)],255)
            if not 256<=np.count_nonzero(mask)<=.85*mask.size:raise ValueError(tr('轮廓太小或覆盖了大部分画面，请重选。'))
            rgb=cv2.cvtColor(self.snapshot,cv2.COLOR_BGR2RGB);kp,_=cv2.SIFT_create().detectAndCompute(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY),mask)
            if len(kp)<8:raise ValueError(tr('区域纹理不足，当前版本需要清晰的印刷或纹理用于重新定位。'))
            model=Path(self.model.text()).resolve();folder=ROOT/'data/object_registrations'/uuid.uuid4().hex;folder.mkdir(parents=True)
            spec=dict(schema=2,name=model.stem,model=str(model),model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                material_sha256=self.inspected['info']['material_sha256'],scale_to_m=self.units.currentData(),
                extents_m=self.inspected['info']['extents_m'],camera_profile=self.snapshot_profile,calibration_sha256=self.calibration_sha,
                outline=self.view.points,centre_policy='fixed model-space bounding-box centre',independent_accuracy_verified=False)
            np.savez(folder/'reference.npz',rgb=rgb,mask=mask);(folder/'object.json').write_text(json.dumps(spec,indent=2),encoding='utf-8')
            self.window.config['fp_registration']=str(folder.relative_to(ROOT));self.window.config['tracking_mode']='fp';self.mode.setCurrentIndex(1);self.view.confirmed=True;self.view.update()
            self.confirm_view.confirmed=True;self.confirm_view.update();self.refresh_library();self.status.setText(tr('注册已保存。返回监视并开始检测；首次加载与配准需要等待。'))
        except Exception as e:self.status.setText(str(e))
    def refresh_library(self):
        self.library.clear()
        for path in sorted((ROOT/'data/object_registrations').glob('*/object.json'),reverse=True):
            try:
                spec=json.loads(path.read_text(encoding='utf-8'))
                if spec.get('schema')==2:self.library.addItem(spec.get('name','Object')+' · '+path.parent.name[:6],str(path.parent))
            except (OSError,ValueError):continue
    def load_selected(self):
        if not self.idle() or not self.library.currentData():return
        try:
            folder=Path(self.library.currentData());spec=json.loads((folder/'object.json').read_text(encoding='utf-8'))
            cal=ROOT/self.window.config.get('calibration','')
            if not cal.is_file() or hashlib.sha256(cal.read_bytes()).hexdigest()!=spec['calibration_sha256'] or profile(spec['camera_profile'])!=profile(self.window.config):
                raise ValueError(tr('相机配置或标定已改变，请重新冻结画面并圈选。'))
            self.model.setText(spec['model']);self.units.setCurrentIndex(self.units.findData(spec['scale_to_m']))
            with np.load(folder/'reference.npz',allow_pickle=False) as f:self.snapshot=cv2.cvtColor(f['rgb'],cv2.COLOR_RGB2BGR)
            self.calibration_sha=spec['calibration_sha256'];self.snapshot_profile=spec['camera_profile']
            if spec.get('extents_m'):
                self.dimensions.setText(tr('模型外形尺寸（毫米）：')+' × '.join(f'{x*1000:.2f}' for x in spec['extents_m']))
            self.view.points=spec['outline'];self.view.confirmed=True;self.view.set_frame(self.snapshot)
            self.window.config['fp_registration']=str(folder.relative_to(ROOT));self.window.config['tracking_mode']='fp';self.mode.setCurrentIndex(1)
            self.status.setText(tr('注册已载入。若相机视角或物体外观变化较大，请重新圈选。'))
        except Exception as e:self.status.setText(str(e))
    def shutdown(self):
        self.freeze_deadline=None
        if not self.model_preview.shutdown():return False
        if self.probe and self.probe.isRunning():self.probe.stop.set();return False
        return True
