"""Offline packaged RGB-D interface checks; does not access any camera."""
import os,json,traceback,tempfile
from pathlib import Path
def run_smoke(w,app):
    if os.environ.get('SMM_PUBLIC_CLEAN_TEST'):
        out=Path(os.environ['SMM_QA_DIR'])
        out.mkdir(parents=True, exist_ok=True)
        from storage import ROOT
        from fp_runtime import DEFAULT_RUNTIME
        checks={
            'no active camera':w.worker is None and not w.camera_setup.has_work(),
            'clean packed UVC defaults':w.config['camera_source']=='packed_uvc' and w.config['tracking_mode']=='circle',
            'no camera identity or calibration':not any(w.config.get(k) for k in ('rgbd_serial','camera_actual','calibration','calibration_profile','calibration_sha256','camera_presets')),
            'no model or registration':not w.object_registration.model.text() and not w.config.get('fp_registration'),
            'no default WSL paths':not any(DEFAULT_RUNTIME.values()) and not (ROOT/'config/fp_backend.json').exists(),
            'no persisted settings':not (ROOT/'config/settings.json').exists(),
            'empty calibration and sessions':not any((ROOT/'calibration').iterdir()) and not any((ROOT/'data/sessions').iterdir()),
        }
        for name in w.page_ids:
            w.navigate(name);app.processEvents()
        checks['all main pages opened']=True
        (out/'clean_result.json').write_text(json.dumps(checks,indent=2),encoding='utf8')
        w.close()
        app.exit(0 if all(checks.values()) else 1)
        return
    from rgbd import is_rgbd
    if not is_rgbd(w.config):
        from legacy_release_smoke import run_smoke
        return run_smoke(w,app)
    from PySide6.QtGui import QFontDatabase
    font=Path('C:/Windows/Fonts/msyh.ttc')
    if font.exists():QFontDatabase.addApplicationFont(str(font))
    out=Path(os.environ.get('SMM_QA_DIR',tempfile.gettempdir()));out.mkdir(parents=True,exist_ok=True);checks=[];code=0
    def check(n,v):
        checks.append(dict(name=n,passed=bool(v)))
        if not v:raise AssertionError(n)
    try:
        check('startup does not open camera',w.worker is None and w.camera_setup.preview is None)
        w.navigate('camera_setup');app.processEvents();page=w.camera_setup
        check('rgbd source selected',page.source_combo.currentData()=='orbbec')
        check('no false left-right splitting',page.stack.currentIndex()==1)
        check('camera page embedded',not page.isWindow())
        check('two selectable wizard steps',len(page.step_buttons)==2)
        page.step_buttons[1].click();app.processEvents()
        check('advanced controls collapsed',page.step_stack.currentIndex()==1 and not page.advanced_panel.isVisible())
        check('next actions in settings',page.step_stack.currentWidget().isAncestorOf(page.monitor_btn))
        page.step_buttons[0].click();app.processEvents()
        check('point cloud export available',page.export_btn.isEnabled())
        w.resize(1450,960);app.processEvents();w.grab().save(str(out/'camera_setup.png'))
        w.navigate('objects');w.object_registration.set_step(0);app.processEvents()
        check('no preloaded object or registration',not w.object_registration.model.text() and not w.config.get('fp_registration'))
        for step in [0,1,2]:w.object_registration.set_step(step);app.processEvents()
        w.navigate('monitor');w.refresh_rgbd_labels();app.processEvents()
        check('monitor has distinct color/depth labels',w.camera_headers[0].text()!=w.camera_headers[1].text())
        check('paired images visible',all(not panel.isHidden() for panel in w.monitor_camera_panels))
        w.image_layout.set_relative(False)
        check('stereo switch stays in monitor',w.page_is('monitor') and page.source_combo.currentData()=='packed_uvc')
        check('stereo restores two eyes',w.camera_headers[0].text()!=w.camera_headers[1].text() and not w.image_layout.relative)
        w.image_layout.set_relative(True)
        check('RGB-D switch stays in monitor',w.page_is('monitor') and page.source_combo.currentData()=='orbbec')
        check('calibration restored for RGB-D',bool(w.config.get('calibration_sha256')))
        check('sidebar has no scrollbar',not w.sidebar.findChildren(__import__('PySide6.QtWidgets',fromlist=['QScrollArea']).QScrollArea))
        from fp_display import update_measurement_cache,select_tracking_images
        live={'tracking_mode':'fp','views':['live'],'detections':[None],
              'host_read_complete_ns':1_480_000_000}
        valid={**live,'measurement_views':['measured'],
               'measurement_detections':[{'box': []}],'measurement_ns':1_000_000_000}
        cache=update_measurement_cache(None,valid,1.24)
        check('FP stays on synchronized view through normal result gap',
              select_tracking_images(live,cache,True,1.48)[0]==['measured'])
        check('FP falls back to live before stale frame can freeze UI',
              select_tracking_images(live,cache,True,1.51)[0]==['live'])
        invalid={**valid,'measurement_detections':[None],'measurement_ns':1_320_000_000}
        check('invalid FP immediately removes stale box',
              update_measurement_cache(cache,invalid,1.46) is None)
        check('old FP result never repaints after full registration',
              update_measurement_cache(None,valid,4.64) is None)
        w.grab().save(str(out/'monitor.png'))
        w.navigate('camera_setup');page.set_step(1);page.advanced_panel.show();app.processEvents()
        from widgets import OptionSwitch
        check('discrete advanced controls use capsule switches',isinstance(page.exposure_mode,OptionSwitch) and isinstance(page.stability,OptionSwitch))
        check('long capsule labels have spare room',all(
            widget.segment_rect(index).width()-widget.fontMetrics().horizontalAdvance(label)>=24
            for widget in [page.exposure_mode,page.rgb_preview] for index,label in enumerate(widget.labels)))
        check('exposure and gain default label',page.exposure.specialValueText()==page.gain.specialValueText() and page.exposure.specialValueText() in ('默认','Default'))
        page.depth_preview.setCurrentIndex(page.depth_preview.findData('fixed'))
        page.depth_near.slider.setValue(37)
        check('near slider updates field',abs(page.depth_near.value()-.37)<.001)
        page.depth_far.edit.setValue(1.48)
        check('far numeric input updates slider',page.depth_far.slider.value()==148)
        check('color range cannot invert',page.depth_near.slider.maximum()==147 and page.depth_far.slider.minimum()==38)
        check('tabletop completion opt-in available',page.stability.findData('plane')>=0)
        w.grab().save(str(out/'advanced.png'))
        for name in ['curves','precision','records','replay','settings']:w.navigate(name);app.processEvents()
        check('all main pages accessible',True)
    except Exception:
        code=1;(out/'failure.txt').write_text(traceback.format_exc(),encoding='utf-8')
    (out/'result.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
    # Loading the bundled model can still be in a QThread. Let closeEvent finish
    # before exiting Qt; immediate app.exit would destroy a running worker.
    from PySide6.QtCore import QTimer
    app.setQuitOnLastWindowClosed(False)
    def finish():
        if not w.isVisible():
            app.exit(code)
            return
        w.close()
        QTimer.singleShot(100,finish)
    finish()
