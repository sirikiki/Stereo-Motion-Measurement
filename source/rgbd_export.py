"""Export actual RGB-D snapshots for reconstruction preparation, with explicit metre units."""
import json,uuid
from datetime import datetime
from pathlib import Path
import numpy as np
from rgbd import xyz_image

def export_snapshot(root,frame,document):
    z=frame['depth_m'];valid=np.isfinite(z)&(z>=.1)&(z<=10)
    if valid.sum()<200:raise ValueError('No usable depth to export. Clear nearby obstructions and check camera status.')
    xyz=xyz_image(z,frame['K'])[valid];color=frame['bgr'][valid][:,::-1]
    folder=Path(root)/(datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]);folder.mkdir(parents=True)
    dtype=np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('red','u1'),('green','u1'),('blue','u1')]);out=np.empty(len(xyz),dtype)
    for i,n in enumerate('xyz'):out[n]=xyz[:,i]
    for i,n in enumerate(['red','green','blue']):out[n]=color[:,i]
    header=f'ply\nformat binary_little_endian 1.0\ncomment units metres; color-camera optical frame\nelement vertex {len(out)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'
    with (folder/'points_m.ply').open('wb') as f:f.write(header.encode());out.tofile(f)
    np.savez(folder/'rgbd.npz',bgr=frame['bgr'],depth_m=z,K=frame['K'],host_read_complete_ns=np.int64(frame['timestamp_ns']))
    (folder/'factory_parameters.json').write_text(json.dumps(document,indent=2),encoding='utf-8')
    (folder/'metadata.json').write_text(json.dumps(dict(points=len(out),units='m',coordinate_frame='undistorted_color_camera_optical',single_view_only=True,multi_view_reconstruction=False,hardware_sync_verified=False,host_read_complete_ns=frame['timestamp_ns']),indent=2),encoding='utf-8')
    return folder
