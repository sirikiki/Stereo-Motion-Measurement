"""Isolated, finite Orbbec v1 C-API audit. Does not change firmware or application settings."""
import ctypes as C
import json, os, sys, time, traceback
from pathlib import Path
import numpy as np
import cv2

from storage import ROOT
LIB=ROOT/'orbbec_sdk'
if not (LIB/'OrbbecSDK.dll').is_file():raise FileNotFoundError('Install Orbbec SDK v1 for Windows x64 and copy the SDK DLLs into the app orbbec_sdk folder. See GETTING_STARTED.txt.')
handles=[os.add_dll_directory(str(LIB))]
sdk=C.CDLL(str(LIB/'OrbbecSDK.dll'))
P=C.c_void_p; U=C.c_uint32; I=C.c_int; F=C.c_float; Q=C.c_uint64; S=C.c_char_p

class Intr(C.Structure):
    _pack_=1
    _fields_=[(n,F) for n in ('fx','fy','cx','cy')]+[('width',C.c_int16),('height',C.c_int16)]
class Dist(C.Structure):
    _pack_=1
    _fields_=[(n,F) for n in ('k1','k2','k3','k4','k5','k6','p1','p2')]
class Trans(C.Structure):
    _pack_=1
    _fields_=[('rot',F*9),('trans',F*3)]
class IntRange(C.Structure):
    _pack_=1
    _fields_=[(name,I) for name in ('cur','max','min','step','def')]

class Param(C.Structure):
    _pack_=1
    _fields_=[('depthIntrinsic',Intr),('rgbIntrinsic',Intr),('depthDistortion',Dist),('rgbDistortion',Dist),('transform',Trans),('isMirrored',C.c_bool)]

def bind(n,ret,*args):
    f=getattr(sdk,n);f.restype=ret;f.argtypes=[*args,C.POINTER(P)]
    def run(*values):
        e=P();v=f(*values,C.byref(e))
        if e:
            sdk.ob_error_message.restype=S;sdk.ob_error_message.argtypes=[P]
            msg=sdk.ob_error_message(e).decode('utf-8','replace')
            sdk.ob_delete_error.argtypes=[P];sdk.ob_delete_error(e)
            raise RuntimeError(n+': '+msg)
        return v.decode('utf-8','replace') if ret==S and v is not None else v
    globals()[n.removeprefix('ob_')]=run

for n,ret,args in [
('create_context',P,()),('delete_context',None,(P,)),('set_logger_to_console',None,(I,)),
('query_device_list',P,(P,)),('device_list_device_count',U,(P,)),('device_list_get_device',P,(P,U)),
('delete_device_list',None,(P,)),('delete_device',None,(P,)),('device_get_device_info',P,(P,)),('delete_device_info',None,(P,)),
('device_get_sensor_list',P,(P,)),('sensor_list_get_sensor_count',U,(P,)),('sensor_list_get_sensor_type',I,(P,U)),('delete_sensor_list',None,(P,)),
('create_pipeline_with_device',P,(P,)),('delete_pipeline',None,(P,)),('pipeline_get_stream_profile_list',P,(P,I)),
('stream_profile_list_count',U,(P,)),('stream_profile_list_get_profile',P,(P,U)),('delete_stream_profile_list',None,(P,)),('delete_stream_profile',None,(P,)),
('stream_profile_format',I,(P,)),('stream_profile_type',I,(P,)),('video_stream_profile_width',U,(P,)),('video_stream_profile_height',U,(P,)),('video_stream_profile_fps',U,(P,)),
('create_config',P,()),('delete_config',None,(P,)),('config_enable_stream',None,(P,P)),('config_set_align_mode',None,(P,I)),
('pipeline_start_with_config',None,(P,P)),('pipeline_stop',None,(P,)),('pipeline_wait_for_frameset',P,(P,U)),('pipeline_get_camera_param',Param,(P,)),
('pipeline_get_camera_param_with_profile',Param,(P,U,U,U,U)),
('device_get_calibration_camera_param_list',P,(P,)),('camera_param_list_count',U,(P,)),
('camera_param_list_get_param',Param,(P,U)),('delete_camera_param_list',None,(P,)),
('device_is_property_supported',C.c_bool,(P,I,I)),('device_get_int_property_range',IntRange,(P,I)),
('device_get_int_property',I,(P,I)),('device_set_int_property',None,(P,I,I)),
('device_get_bool_property',C.c_bool,(P,I)),('device_set_bool_property',None,(P,I,C.c_bool)),
('pipeline_enable_frame_sync',None,(P,)),('frameset_depth_frame',P,(P,)),('frameset_color_frame',P,(P,)),('frameset_ir_frame',P,(P,)),
('video_frame_width',U,(P,)),('video_frame_height',U,(P,)),('frame_data',P,(P,)),('frame_data_size',U,(P,)),('frame_format',I,(P,)),
('frame_index',Q,(P,)),('frame_time_stamp_us',Q,(P,)),('frame_system_time_stamp_us',Q,(P,)),('depth_frame_get_value_scale',F,(P,)),('delete_frame',None,(P,)),
('create_pointcloud_filter',P,()),('pointcloud_filter_set_camera_param',None,(P,Param)),('pointcloud_filter_set_point_format',None,(P,I)),
('pointcloud_filter_set_position_data_scale',None,(P,F)),('filter_process',P,(P,P)),('delete_filter',None,(P,)),
]:bind('ob_'+n,ret,*args)
for n in ['name','serial_number','firmware_version','usb_type','connection_type','hardware_version','asicName']:
    bind('ob_device_info_'+n,S,P)

def struct_dict(x):
    return {n:struct_dict(getattr(x,n)) if isinstance(getattr(x,n),C.Structure) else list(getattr(x,n)) if isinstance(getattr(x,n),C.Array) else getattr(x,n) for n,_ in x._fields_}

def dump(name,obj):
    (ROOT/name).write_text(json.dumps(obj,indent=2,ensure_ascii=False),encoding='utf-8')

def save_image(path,arr):
    ok,buf=cv2.imencode(Path(path).suffix,arr)
    if not ok:raise RuntimeError("Image encoding failed")
    buf.tofile(str(path))

def frame_array(f):
    w=video_frame_width(f);h=video_frame_height(f);fmt=frame_format(f);n=frame_data_size(f)
    raw=np.frombuffer(C.string_at(frame_data(f),n),np.uint8).copy()
    if fmt==8:return raw.view(np.uint16).reshape(h,w)
    if fmt==5:return cv2.imdecode(raw,cv2.IMREAD_COLOR)
    if fmt==22:return cv2.cvtColor(raw.reshape(h,w,3),cv2.COLOR_RGB2BGR)
    if fmt==23:return raw.reshape(h,w,3)
    if fmt==0:return cv2.cvtColor(raw.reshape(h,w,2),cv2.COLOR_YUV2BGR_YUY2)
    if fmt==1:return cv2.cvtColor(raw.reshape(h,w,2),cv2.COLOR_YUV2BGR_YUY2)
    if fmt==9:return raw.reshape(h,w)
    if fmt==25:return cv2.cvtColor(raw.reshape(h,w,4),cv2.COLOR_BGRA2BGR)
    raise RuntimeError(f'Unsupported frame format {fmt} bytes {n} at {w}x{h}')

