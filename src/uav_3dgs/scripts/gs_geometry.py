"""Geometry and file formats; body is FAST-LIVO IMU, camera is optical xyz."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def stamp_ns(stamp):
    return int(stamp.sec)*1000000000+int(stamp.nanosec)


def pose_matrix(position, quaternion_xyzw):
    p=np.asarray(position,dtype=float);q=np.asarray(quaternion_xyzw,dtype=float)
    if p.shape!=(3,) or q.shape!=(4,) or not np.isfinite(np.r_[p,q]).all() or np.linalg.norm(q)<1e-8:
        raise ValueError('invalid odometry pose')
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(q).as_matrix();T[:3,3]=p
    return T


def camera_from_world(T_world_body, R_camera_body, t_camera_body):
    T=np.asarray(T_world_body);R=np.asarray(R_camera_body)
    Rcw=R@T[:3,:3].T
    tcw=np.asarray(t_camera_body)-Rcw@T[:3,3]
    return Rcw,tcw


def cloud_xyz(msg):
    types={7:'f4',8:'f8'}
    fields={f.name:f for f in msg.fields};entries=[]
    for name in ['x','y','z']:
        f=fields.get(name)
        if f is None or f.datatype not in types or f.count!=1:
            raise ValueError('PointCloud2 requires scalar float xyz')
        entries.append((name,('>' if msg.is_bigendian else '<')+types[f.datatype],int(f.offset)))
    dtype=np.dtype({'names':[v[0] for v in entries], 'formats':[v[1] for v in entries],
                    'offsets':[v[2] for v in entries], 'itemsize':int(msg.point_step)})
    if msg.row_step<msg.width*msg.point_step or len(msg.data)<msg.row_step*msg.height:
        raise ValueError('truncated point cloud')
    a=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
    xyz=np.column_stack([a[n].ravel() for n in ['x','y','z']]).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def projected_colored_points(xyz_body, T_world_body, R_camera_body, t_camera_body, K, bgr, max_points):
    import cv2
    xyz=np.asarray(xyz_body,dtype=np.float32)
    cam=xyz@np.asarray(R_camera_body).T+np.asarray(t_camera_body)
    mask=np.isfinite(cam).all(axis=1)&(cam[:,2]>.3)
    xyz,cam=xyz[mask],cam[mask]
    uv=cam@np.asarray(K).T
    uv=uv[:,:2]/uv[:,2:3]
    h,w=bgr.shape[:2];valid=(uv[:,0]>=1)&(uv[:,0]<w-1)&(uv[:,1]>=1)&(uv[:,1]<h-1)
    xyz,uv=xyz[valid],uv[valid]
    if max_points and len(xyz)>max_points:
        indices=np.linspace(0,len(xyz)-1,max_points,dtype=int);xyz,uv=xyz[indices],uv[indices]
    ij=np.rint(uv).astype(int);rgb=bgr[ij[:,1],ij[:,0]][:,::-1].copy()
    world=xyz@T_world_body[:3,:3].T+T_world_body[:3,3]
    return world.astype(np.float32),rgb


def atomic_json(path,data):
    path=Path(path);temp=path.with_name(path.name+'.tmp')
    temp.write_text(json.dumps(data,ensure_ascii=False,indent=2));temp.replace(path)


def write_ply(path,xyz,rgb):
    xyz=np.asarray(xyz,dtype=np.float32);rgb=np.asarray(rgb,dtype=np.uint8)
    data=np.zeros(len(xyz),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('nx','<f4'),('ny','<f4'),('nz','<f4'),('red','u1'),('green','u1'),('blue','u1')])
    for i,n in enumerate(['x','y','z']):data[n]=xyz[:,i]
    for i,n in enumerate(['red','green','blue']):data[n]=rgb[:,i]
    header='ply\nformat binary_little_endian 1.0\nelement vertex '+str(len(xyz))+'\n'
    header+=''.join('property float '+n+'\n' for n in ['x','y','z','nx','ny','nz'])
    header+=''.join('property uchar '+n+'\n' for n in ['red','green','blue'])+'end_header\n'
    with Path(path).open('wb') as f:f.write(header.encode());f.write(data.tobytes())
