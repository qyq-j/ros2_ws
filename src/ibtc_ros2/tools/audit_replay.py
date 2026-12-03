import json
import pathlib
import sqlite3
import sys
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
root=pathlib.Path(sys.argv[1]);db=next((root/'outputs').glob('*.db3'))
c=sqlite3.connect('file:'+str(db)+'?mode=ro',uri=True)
streams={};positions=[];result={'integrity':c.execute('PRAGMA quick_check').fetchone()[0]}
for tid,name,typ in c.execute('SELECT id,name,type FROM topics').fetchall():
    cls=get_message(typ);stamps=[]
    for (data,) in c.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,)):
        m=deserialize_message(data,cls);stamps.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
        if name.endswith('/aft_mapped_to_init'):
            p=m.pose.pose.position;positions.append([p.x,p.y,p.z])
    streams[name.rsplit('/',1)[-1]]=np.asarray(stamps)
    result[name]={'count':len(stamps),'first':stamps[0] if stamps else None,'last':stamps[-1] if stamps else None}
odom=streams['aft_mapped_to_init'];img=streams['rgb_img'];j=np.clip(np.searchsorted(odom,img),0,len(odom)-1);k=np.clip(j-1,0,len(odom)-1)
errors=np.minimum(abs(img-odom[j]),abs(img-odom[k]))
result['image_nearest_odom_ms']={'median':float(np.median(errors)*1000),'p95':float(np.percentile(errors,95)*1000),'max':float(errors.max()*1000),'note':'Nearest header difference measures temporal proximity, not proof of correct exposure-time pose.'}
xyz=np.asarray(positions);result['trajectory']={'min':xyz.min(axis=0).tolist(),'max':xyz.max(axis=0).tolist(),'max_step_m':float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).max()),'finite':bool(np.isfinite(xyz).all())}
print(json.dumps(result,indent=2));c.close()
