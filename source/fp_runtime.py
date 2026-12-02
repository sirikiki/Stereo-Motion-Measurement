"""Configurable, optional FP runtime. The Windows UI never imports torch."""
from pathlib import Path
import json, os, sys, re

DEFAULT_RUNTIME = dict(distribution='', environment='', repository='')


def app_root():
    return Path(sys.executable).resolve().parent if getattr(sys,'frozen',False) else Path(__file__).resolve().parents[1]


def runtime_scripts():
    return app_root()/'fp_backend' if getattr(sys,'frozen',False) else Path(__file__).resolve().parent


def validate_runtime(value):
    result=dict(DEFAULT_RUNTIME,**value)
    if not isinstance(result['distribution'],str) or not re.fullmatch(r'[A-Za-z0-9_. -]{1,100}',result['distribution']):
        raise ValueError('Enter a valid WSL distribution name.')
    for key in ('environment','repository'):
        if not isinstance(result[key],str) or not result[key].startswith('/') or any(c in result[key] for c in ('\n','\r','\0')):
            raise ValueError('FP '+key+' must be an absolute Linux path.')
    return {key:result[key] for key in DEFAULT_RUNTIME}


def load_runtime():
    path=app_root()/'config/fp_backend.json'
    if not path.exists():
        raise ValueError('Configure the WSL environment in Object registration before starting FoundationPose.')
    return validate_runtime(json.loads(path.read_text(encoding='utf-8')))


def save_runtime(value):
    value=validate_runtime(value);path=app_root()/'config/fp_backend.json';path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,indent=2),encoding='utf-8');temp.replace(path)


def linux_path(path):
    p=Path(path).resolve()
    if len(p.drive)!=2 or p.drive[1]!=':':raise ValueError('Use a local Windows drive (UNC shares are not supported by this FP backend).')
    return '/mnt/'+p.drive[0].lower()+p.as_posix()[2:]


def registration_path(value):
    p=Path(value)
    if not p.is_absolute():return app_root()/p
    if p.is_dir():return p
    # Existing registrations use a random UUID; permit moving the entire app folder.
    if re.fullmatch(r'[a-f0-9]{32}',p.name):
        moved=app_root()/'data/object_registrations'/p.name
        if (moved/'object.json').is_file():return moved
    return p
