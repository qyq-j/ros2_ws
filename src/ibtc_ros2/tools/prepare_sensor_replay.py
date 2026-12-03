"""Create a separate raw-only bag indexed by sensor acquisition timestamps.
No message headers or input files are changed. Isolate replay topics and clock
with remapping while retaining the user's ROS_DOMAIN_ID=20.
"""
import pathlib
import sqlite3
import sys
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
cfg=yaml.safe_load(pathlib.Path(sys.argv[1]).read_text())
root=pathlib.Path(sys.argv[2]);root.mkdir(parents=True,exist_ok=True)
keep={'/rplidar_ros/out','/sim/imu','/sim_camera/rgb/image_raw','/sim_camera/rgb/camera_info'}
for role in ['reference','query']:
    source=pathlib.Path(cfg[role+'_bag']);dest=root/(source.parent.name+'_sensor_time')
    if dest.exists():raise RuntimeError('Refusing overwrite: '+str(dest))
    con=sqlite3.connect('file:'+str(source/'bag_0.db3')+'?mode=ro',uri=True)
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(dest),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    entries=[];topic_info={}
    for tid,name,typ,qos in con.execute('SELECT id,name,type,offered_qos_profiles FROM topics').fetchall():
        if name not in keep:continue
        topic_info[tid]=name
        writer.create_topic(rosbag2_py.TopicMetadata(name=name,type=typ,serialization_format='cdr',offered_qos_profiles=qos))
        cls=get_message(typ)
        for mid,data in con.execute('SELECT id,data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,)):
            m=deserialize_message(data,cls);stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            entries.append((stamp,tid,mid))
    entries.sort()
    for stamp,tid,mid in entries:
        data=con.execute('SELECT data FROM messages WHERE id=?',(mid,)).fetchone()[0]
        writer.write(topic_info[tid],data,stamp)
    del writer
    con.close()
    print(role,str(dest),'messages',len(entries),'duration_s',(entries[-1][0]-entries[0][0])/1e9,flush=True)
