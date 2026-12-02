"""Bounded asynchronous mesh preview. Display geometry never changes inference assets."""
from pathlib import Path
import numpy as np
from PySide6.QtCore import QThread, Signal, QTimer
from PySide6.QtWidgets import QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton
from i18n import tr

class MeshLoader(QThread):
    loaded=Signal(object)
    def __init__(self,path):
        super().__init__();self.path=path
    def run(self):
        try:
            import trimesh
            path=Path(self.path)
            if not path.is_file() or path.stat().st_size>64*1024*1024:raise ValueError('Preview requires a model smaller than 64 MB.')
            mesh=trimesh.load(str(path),force='mesh',process=False)
            if not isinstance(mesh,trimesh.Trimesh) or not 1<=len(mesh.faces)<=250000:raise ValueError('Preview supports up to 250,000 triangles.')
            texture=None;uv=None
            if getattr(mesh.visual,'kind',None)=='texture':
                material=mesh.visual.material
                image=getattr(material,'image',None)
                if image is None:image=getattr(material,'baseColorTexture',None)
                if image is not None and getattr(mesh.visual,'uv',None) is not None:
                    image=image.convert('RGBA');image.thumbnail((4096,4096))
                    texture=np.ascontiguousarray(np.asarray(image)[::-1])
                    uv=np.ascontiguousarray(mesh.visual.uv,dtype=np.float32)
            v=np.asarray(mesh.vertices,dtype=np.float32);f=np.asarray(mesh.faces,dtype=np.uint32)
            if not np.isfinite(v).all() or not len(v):raise ValueError('Invalid geometry')
            extent=np.ptp(v,axis=0);size=float(extent.max())
            if size<=0:raise ValueError('Empty geometry')
            v=(v-(v.min(axis=0)+v.max(axis=0))/2)/size*2
            colors=None
            try:
                visual=mesh.visual.to_color() if hasattr(mesh.visual,'to_color') else mesh.visual
                colors=np.asarray(visual.vertex_colors,dtype=np.float32)/255
                if len(colors)!=len(v):colors=None
            except Exception:pass
            self.loaded.emit(dict(path=self.path,vertices=v,faces=f,colors=colors,extent=extent,texture=texture,uv=uv))
        except Exception as e:self.loaded.emit(dict(path=self.path,error=str(e)))

class ModelPreview(QWidget):
    def __init__(self,parent=None):
        super().__init__(parent);self.worker=None;self.requested='';self.item=None
        layout=QVBoxLayout(self);layout.setContentsMargins(0,4,0,0)
        row=QHBoxLayout();self.note=QLabel(tr('模型几何预览 · 左键旋转，滚轮缩放'));self.note.setWordWrap(True);row.addWidget(self.note,1)
        reset=QPushButton(tr('复位视角'));reset.clicked.connect(self.reset_view);row.addWidget(reset);layout.addLayout(row)
        self.view=None
        try:
            import pyqtgraph.opengl as gl
            self.view=OrbitView();self.view.setBackgroundColor('#edf2f8');self.view.setMinimumHeight(180)
            self.view.setCameraPosition(distance=7.5,elevation=22,azimuth=35);layout.addWidget(self.view,1)
            axis=gl.GLAxisItem();axis.setSize(1.3,1.3,1.3);self.view.addItem(axis)
        except Exception as e:layout.addWidget(QLabel('3D preview unavailable: '+str(e)))
        self.debounce=QTimer(self);self.debounce.setSingleShot(True);self.debounce.timeout.connect(self.start_load)
    def reset_view(self):
        if self.view:self.view.setCameraPosition(distance=7.5,elevation=22,azimuth=35)
    def request(self,path):
        self.requested=str(path).strip()
        if self.item is not None and self.view is not None:self.release_item()
        self.note.setText(tr('模型几何预览 · 左键旋转，滚轮缩放'))
        self.debounce.start(350)
    def start_load(self):
        if self.worker and self.worker.isRunning():return
        if not self.requested or self.view is None:return
        self.worker=MeshLoader(self.requested);self.worker.loaded.connect(self.show_mesh);self.worker.finished.connect(self.load_finished);self.worker.start()
    def load_finished(self):
        if self.worker and self.worker.path!=self.requested:self.debounce.start(1)
    def show_mesh(self,result):
        if result['path']!=self.requested:return
        if 'error' in result:self.note.setText(tr('模型预览不可用：')+result['error']);return
        import pyqtgraph.opengl as gl
        if self.item is not None:self.release_item()
        if result.get('texture') is not None:
            self.item=TexturedMesh(result)
        else:
            data=gl.MeshData(vertexes=result['vertices'],faces=result['faces'],vertexColors=result['colors'])
            self.item=gl.GLMeshItem(meshdata=data,smooth=False,drawEdges=False,color=(.25,.55,.8,1),shader=None)
        self.view.addItem(self.item);self.reset_view()
        self.note.setText(tr('模型几何预览 · 左键旋转，滚轮缩放'))
    def release_item(self):
        self.view.makeCurrent()
        if hasattr(self.item,'release'):self.item.release()
        self.view.removeItem(self.item);self.item=None;self.view.doneCurrent()
    def shutdown(self):
        self.debounce.stop()
        return not (self.worker and self.worker.isRunning())


import pyqtgraph.opengl as gl
from pyqtgraph.opengl.GLGraphicsItem import GLGraphicsItem
from PySide6.QtCore import Qt
from OpenGL import GL

class OrbitView(gl.GLViewWidget):
    """Track pointer position directly; quaternion orbit has no pole clamp."""
    def __init__(self):
        super().__init__(rotationMethod='quaternion');self.drag_pos=None
    def setCameraPosition(self,pos=None,distance=None,elevation=None,azimuth=None,rotation=None):
        from PySide6.QtGui import QQuaternion
        if elevation is not None or azimuth is not None:
            eu=self.opts['rotation'].toEulerAngles()
            rotation=QQuaternion.fromEulerAngles(eu.x() if elevation is None else elevation-90,eu.y(),eu.z() if azimuth is None else -azimuth-90)
        super().setCameraPosition(pos=pos,distance=distance,rotation=rotation)
    def mousePressEvent(self,e):
        self.drag_pos=e.position();e.accept()
    def mouseMoveEvent(self,e):
        if self.drag_pos is not None and e.buttons() & Qt.LeftButton:
            delta=e.position()-self.drag_pos;self.drag_pos=e.position()
            self.orbit(-delta.x()*.6,delta.y()*.6);e.accept()
        else:super().mouseMoveEvent(e)
    def mouseReleaseEvent(self,e):
        self.drag_pos=None;e.accept()

class TexturedMesh(GLGraphicsItem):
    """Real UV texture sampling rather than interpolated vertex colours."""
    def __init__(self,data):
        super().__init__();self.setGLOptions('opaque');self.texture=None
        self.vertices=np.ascontiguousarray(data['vertices'][data['faces']].reshape(-1,3),dtype=np.float32)
        self.uv=np.ascontiguousarray(data['uv'][data['faces']].reshape(-1,2),dtype=np.float32)
        self.image=data['texture']
    def paint(self):
        self.setupGLState()
        GL.glPushAttrib(GL.GL_ALL_ATTRIB_BITS);GL.glPushClientAttrib(GL.GL_CLIENT_VERTEX_ARRAY_BIT)
        GL.glMatrixMode(GL.GL_PROJECTION);GL.glPushMatrix();GL.glLoadMatrixf(np.array(self.view().currentProjection().data(),dtype=np.float32))
        GL.glMatrixMode(GL.GL_MODELVIEW);GL.glPushMatrix();GL.glLoadMatrixf(np.array(self.view().currentModelView().data(),dtype=np.float32))
        try:
            GL.glDisable(GL.GL_LIGHTING);GL.glDisable(GL.GL_CULL_FACE);GL.glEnable(GL.GL_TEXTURE_2D)
            if self.texture is None:
                self.texture=GL.glGenTextures(1);GL.glBindTexture(GL.GL_TEXTURE_2D,self.texture)
                GL.glTexParameteri(GL.GL_TEXTURE_2D,GL.GL_TEXTURE_MIN_FILTER,GL.GL_LINEAR)
                GL.glTexParameteri(GL.GL_TEXTURE_2D,GL.GL_TEXTURE_MAG_FILTER,GL.GL_LINEAR)
                GL.glTexParameteri(GL.GL_TEXTURE_2D,GL.GL_TEXTURE_WRAP_S,GL.GL_REPEAT)
                GL.glTexParameteri(GL.GL_TEXTURE_2D,GL.GL_TEXTURE_WRAP_T,GL.GL_REPEAT)
                h,w=self.image.shape[:2];GL.glTexImage2D(GL.GL_TEXTURE_2D,0,GL.GL_RGBA,w,h,0,GL.GL_RGBA,GL.GL_UNSIGNED_BYTE,self.image)
            GL.glBindTexture(GL.GL_TEXTURE_2D,self.texture);GL.glColor4f(1,1,1,1)
            GL.glEnableClientState(GL.GL_VERTEX_ARRAY);GL.glEnableClientState(GL.GL_TEXTURE_COORD_ARRAY)
            GL.glVertexPointer(3,GL.GL_FLOAT,0,self.vertices);GL.glTexCoordPointer(2,GL.GL_FLOAT,0,self.uv)
            GL.glDrawArrays(GL.GL_TRIANGLES,0,len(self.vertices))
        finally:
            GL.glMatrixMode(GL.GL_MODELVIEW);GL.glPopMatrix();GL.glMatrixMode(GL.GL_PROJECTION);GL.glPopMatrix();GL.glPopClientAttrib();GL.glPopAttrib()
    def release(self):
        if self.texture is not None:GL.glDeleteTextures([self.texture]);self.texture=None
