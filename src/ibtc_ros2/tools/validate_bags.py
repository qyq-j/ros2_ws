"""Read-only bag validation. Results are not localization accuracy metrics."""
import json
import pathlib
import sqlite3
import sys
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def validate(path):
    db=sqlite3.connect('file:'+str(pathlib.Path(path)/'bag_0.db3')+'?mode=ro',uri=True)
    result={'bag':path,'sqlite_check':db.execute('PRAGMA quick_check').fetchone()[0]}
    topics=db.execute('SELECT id,name,type FROM topics').fetchall()
    streams={}; poses=[]; images=[]; cameras=[]; cloud_stats=[]
    for tid,name,typ in topics:
        if name not in ['/fastlio2/body_cloud','/fastlio2/lio_odom','/sim_camera/rgb/image_raw','/sim_camera/rgb/camera_info','/sim/imu']:continue
        cls=get_message(typ); stamps=[]; frames=set(); bad_quat=0
        for i,(data,) in enumerate(db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,))):
            m=deserialize_message(data,cls)
            stamps.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9);frames.add(m.header.frame_id)
            if name.endswith('lio_odom'):
                p=m.pose.pose.position;q=m.pose.pose.orientation
                poses.append([p.x,p.y,p.z,q.x,q.y,q.z,q.w]);bad_quat+=abs(np.linalg.norm([q.x,q.y,q.z,q.w])-1)>1e-3
            if name.endswith('image_raw') and i%50==0:
                a=np.asarray(m.data,dtype=np.uint8);channels=3 if m.encoding in ['rgb8','bgr8'] else 1
                valid=len(a)==m.height*m.step
                images.append({'width':m.width,'height':m.height,'encoding':m.encoding,'valid_size':valid,'mean':float(a.mean()),'std':float(a.std())})
            if name.endswith('camera_info') and i%50==0:
                cameras.append({'width':m.width,'height':m.height,'K':list(m.k),'D':list(m.d),'distortion':m.distortion_model})
            if name.endswith('body_cloud') and i%50==0:
                fields={f.name:f for f in m.fields}
                if all(k in fields and fields[k].datatype==7 for k in ['x','y','z']):
                    dt=np.dtype({'names':['x','y','z'],'formats':[('>' if m.is_bigendian else '<')+'f4']*3,'offsets':[fields[k].offset for k in ['x','y','z']],'itemsize':m.point_step})
                    c=np.ndarray((m.height,m.width),dtype=dt,buffer=bytes(m.data),strides=(m.row_step,m.point_step))
                    xyz=np.stack([c[k].ravel() for k in ['x','y','z']],axis=1)
                    cloud_stats.append({'points':len(xyz),'finite_fraction':float(np.isfinite(xyz).all(axis=1).mean()),'max_range':float(np.nanmax(np.linalg.norm(xyz,axis=1)))})
        stamps=np.asarray(stamps);delta=np.diff(stamps)
        streams[name]=stamps
        result[name]={'count':len(stamps),'frames':sorted(frames),'header_duration_s':float(stamps[-1]-stamps[0]) if len(stamps)>1 else 0,'nonmonotonic':int((delta<0).sum()),'duplicates':int((delta==0).sum()),'gap_p50_s':float(np.median(delta)) if len(delta) else None,'gap_max_s':float(delta.max()) if len(delta) else None}
        if name.endswith('lio_odom'):result[name]['bad_quaternion_count']=int(bad_quat)
    def nearest(a,b):
        idx=np.searchsorted(b,a);idx=np.clip(idx,0,len(b)-1)
        return np.minimum(abs(a-b[idx]),abs(a-b[np.clip(idx-1,0,len(b)-1)]))
    odom=streams['/fastlio2/lio_odom']
    for name in ['/fastlio2/body_cloud','/sim_camera/rgb/image_raw']:
        d=nearest(streams[name],odom)
        result[name]['nearest_odom_error_ms']={'p50':float(np.median(d)*1000),'p95':float(np.percentile(d,95)*1000),'max':float(d.max()*1000),'within_50ms_fraction':float((d<=0.05).mean())}
    p=np.asarray(poses);xyz=p[:,:3]
    result['trajectory']={'first':xyz[0].tolist(),'last':xyz[-1].tolist(),'min':xyz.min(axis=0).tolist(),'max':xyz.max(axis=0).tolist(),'length_m':float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum()),'max_step_m':float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).max()),'all_finite':bool(np.isfinite(p).all())}
    result['image_samples']=images;result['camera_samples']=cameras;result['cloud_samples']=cloud_stats
    db.close();return result,xyz,odom

selection=yaml.safe_load(pathlib.Path(sys.argv[1]).read_text())
ref,rp,rt=validate(selection['reference_bag']);query,qp,qt=validate(selection['query_bag'])
from scipy.spatial import cKDTree
dist,_=cKDTree(rp).query(qp)
report={'reference':ref,'query':query,'cross_session':{'header_gap_s':float(qt[0]-rt[-1]),'endpoint_distance_m':float(np.linalg.norm(qp[0]-rp[-1])),'nearest_reference_position_m_p50':float(np.median(dist)),'query_within_2m_fraction':float((dist<2).mean()),'caveat':'Position coverage assumes both bags share the same unchanged odometry origin; not ground-truth overlap or relocalization accuracy.'}}
print(json.dumps(report,indent=2))
