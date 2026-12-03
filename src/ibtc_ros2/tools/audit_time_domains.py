"""Audit receipt/header clock relationships without rewriting recordings.
Receipt-time pairing is diagnostic only, not measurement-time synchronization.
"""
import json
import pathlib
import sqlite3
import sys
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def audit(path):
    db=sqlite3.connect('file:'+str(pathlib.Path(path)/'bag_0.db3')+'?mode=ro',uri=True)
    streams={}
    for tid,name,typ in db.execute('SELECT id,name,type FROM topics').fetchall():
        if name not in ['/sim_camera/rgb/image_raw','/rplidar_ros/out','/fastlio2/lio_odom','/fastlio2/body_cloud']:continue
        cls=get_message(typ);rows=[]
        for receipt,data in db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,)):
            m=deserialize_message(data,cls)
            rows.append((receipt*1e-9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9))
        streams[name]=np.array(rows)
    result={}
    for name,a in streams.items():
        x=a[:,0]-a[0,0];y=a[:,1]-a[0,1]
        fit=np.polyfit(x,y,1);res=y-np.polyval(fit,x)
        result[name]={'first_receipt':a[0,0],'first_header':a[0,1],'header_per_wall_second':float(fit[0]),'affine_residual_ms_p95':float(np.percentile(abs(res),95)*1000),'affine_residual_ms_max':float(abs(res).max()*1000)}
    img=streams['/sim_camera/rgb/image_raw'];lid=streams['/rplidar_ros/out'];odom=streams['/fastlio2/lio_odom']
    def nearest(source,target):
        j=np.clip(np.searchsorted(target,source),0,len(target)-1);k=np.clip(j-1,0,len(target)-1)
        return np.where(abs(target[j]-source)<abs(target[k]-source),j,k)
    j=nearest(img[:,1],lid[:,1]);d=img[:,1]-lid[j,1]
    result['raw_image_lidar_header_difference_ms']={'p50':float(np.median(abs(d))*1000),'p95':float(np.percentile(abs(d),95)*1000),'max':float(abs(d).max()*1000)}
    j=nearest(odom[:,0],lid[:,0]);d=odom[:,0]-lid[j,0]
    result['odom_lidar_nearest_receipt_DIAGNOSTIC_ONLY']={'signed_median_ms':float(np.median(d)*1000),'absolute_p95_ms':float(np.percentile(abs(d),95)*1000),'reused_lidar_matches':int(len(j)-len(np.unique(j))),'note':'Small receipt differences do not prove correspondence: frontend computation latency is unknown.'}
    db.close();return result
cfg=yaml.safe_load(pathlib.Path(sys.argv[1]).read_text())
print(json.dumps({role:audit(cfg[role+'_bag']) for role in ['reference','query']},indent=2))
