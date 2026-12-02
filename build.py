"""Build the portable release on Windows; do not package acquired data."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
root=Path(__file__).resolve().parent
name='Stereo Motion Measurement'
native=root/'native'
if (native/'depth_reprojection.c').is_file():
    compiler=shutil.which('gcc')
    if not compiler:
        raise RuntimeError('MinGW-w64 GCC is required to build the RGB-D depth projection library')
    subprocess.run([compiler,'-O3','-shared','-static-libgcc','-o',str(native/'depth_reprojection.dll'),
                    str(native/'depth_reprojection.c')],check=True)
if (native/'uvc_modes.cpp').is_file():
    compiler=shutil.which('g++')
    if not compiler:
        raise RuntimeError('MinGW-w64 G++ is required to build DirectShow mode discovery')
    subprocess.run([compiler,'-std=c++11','-O2','-shared','-static','-static-libgcc','-static-libstdc++',
                    '-o',str(native/'uvc_modes.dll'),str(native/'uvc_modes.cpp'),'-lstrmiids','-lole32'],check=True)
env=os.environ.copy()
windows=Path(os.environ.get('SystemRoot','C:/Windows'))
env['PATH']=os.pathsep.join([str(Path(sys.executable).parent),str(windows/'System32'),str(windows)])
version_args=[]
if (root/'version_info.txt').is_file():version_args=['--version-file',str(root/'version_info.txt')]
subprocess.run([sys.executable,'-m','PyInstaller',*version_args,'--noconfirm','--clean','--windowed','--onedir','--name',name,
 '--icon',str(root/'assets/app.ico'),'--distpath',str(root/'dist'),'--workpath',str(root/'build/work'),
 '--specpath',str(root/'build'),'--paths',str(root/'source'),'--add-data',str(root/'source/translations.json')+';.',
 '--add-data',str(root/'assets/app.ico')+';assets','--collect-submodules','OpenGL','--collect-data','pyqtgraph','--exclude-module','matplotlib',
 '--exclude-module','PySide6.QtWebEngineCore','--exclude-module','PySide6.QtWebEngineWidgets',
 '--exclude-module','PySide6.QtQml','--exclude-module','PySide6.QtQuick',str(root/'source/app.py')],check=True,env=env)
dest=root/'dist'/name
for folder in ['source','assets','THIRD_PARTY_LICENSES','native']:
 if (root/folder).is_dir():shutil.copytree(root/folder,dest/folder,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__'))
(dest/'calibration').mkdir(exist_ok=True)
(dest/'config').mkdir(exist_ok=True)
shutil.copy2(root/'config/defaults.json',dest/'config/defaults.json')
for folder in ['data/sessions','data/history','logs']:(dest/folder).mkdir(parents=True,exist_ok=True)
for f in ['requirements.txt','build.py','.gitignore','VERSION.txt','version_info.txt']:
 if (root/f).exists():shutil.copy2(root/f,dest/f)
if (dest/'_internal/icuuc.dll').exists():raise RuntimeError('Unexpected app-local ICU DLL')
print(dest)

# Linux-only files are external to the frozen Windows Python importer.
backend=dest/'fp_backend';backend.mkdir(exist_ok=True)
for filename in ['fp_launch.sh','fp_backend.py','fp_quality.py','fp_transport.py']:
 shutil.copy2(root/'source'/filename,backend/filename)
for name in ('GETTING_STARTED.txt','THIRD_PARTY_NOTICES.txt'):
 shutil.copy2(root/name,dest/name)
(dest/'orbbec_sdk').mkdir(exist_ok=True)


# Trim unused Qt plug-ins pulled in by PyInstaller and their private dependencies.
for relative_path in (
    '_internal/PySide6/plugins/imageformats/qpdf.dll',
    '_internal/PySide6/plugins/platforminputcontexts/qtvirtualkeyboardplugin.dll',
    '_internal/Qt6Pdf.dll',
    '_internal/Qt6Qml.dll',
    '_internal/Qt6QmlMeta.dll',
    '_internal/Qt6QmlModels.dll',
    '_internal/Qt6QmlWorkerScript.dll',
    '_internal/Qt6Quick.dll',
    '_internal/Qt6VirtualKeyboard.dll',
):
    (dest / relative_path).unlink(missing_ok=True)
