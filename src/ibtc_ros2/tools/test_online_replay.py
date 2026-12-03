"""Exercise the actual online ROS node with isolated replay topics/domain 20."""
import heapq
import json
import pathlib
import signal
import sqlite3
import subprocess
import tempfile
import time
import sys
import yaml
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image,PointCloud2
from std_msgs.msg import String,Bool

root=pathlib.Path.home()/'indoor_uav_ws/datasets/ibtc/derived'
query=root/'query_20261102_180149_frontend_20261103_091750'
raw=root/'query_20261102_180149_sensor_time'
out=pathlib.Path(tempfile.mkdtemp(prefix='ibtc_online_test_'));trajectory=out/'trajectory.txt';trajectory.touch()
rclpy.init();node=rclpy.create_node('ibtc_online_replay_test')
imagepub=node.create_publisher(Image,'/ibtc_test/image',5)
cloudpub=node.create_publisher(PointCloud2,'/ibtc_test/cloud',100)
statuses=[];flags=[];handoff=[];localizer=None;local_log=None
subs=[node.create_subscription(String,'/ibtc_test/status',lambda m:statuses.append(json.loads(m.data)),20),node.create_subscription(Bool,'/ibtc_test/verified',lambda m:flags.append(m.data),20)]
log=(out/'node.log').open('w')
if '--handoff' in sys.argv:
    config=yaml.safe_load((pathlib.Path.home()/'indoor_uav_ws/src/FASTLIO2_ROS2/localizer/config/localizer.yaml').read_text())
    config.update(cloud_topic='/ibtc/body_cloud',odom_topic='/ibtc/odom',map_frame='ibtc_reference')
    configfile=out/'localizer.yaml';configfile.write_text(yaml.safe_dump(config));local_log=(out/'localizer.log').open('w')
    localizer=subprocess.Popen(['ros2','run','localizer','localizer_node','--ros-args','-r','__ns:=/ibtc_localizer',
        '-r','/tf:=/ibtc_test/localizer_tf','-p','config_path:='+str(configfile)],stdout=local_log,stderr=subprocess.STDOUT,start_new_session=True)
subs.append(node.create_subscription(String,'/ibtc/handoff_status',lambda m:handoff.append(json.loads(m.data)),20))
proc=subprocess.Popen(['ros2','run','ibtc_ros2','online_node.py','--ros-args','-r','__node:=ibtc_test_node',
 '-p','enable_handoff:='+('true' if localizer else 'false'),
 '-p','trajectory_file:='+str(trajectory),'-p','cloud_input:=world_ordered','-p','vehicle_model:=iris_mr20_2mmw','-p','image_topic:=/ibtc_test/image','-p','cloud_topic:=/ibtc_test/cloud',
 '-r','/ibtc/status:=/ibtc_test/status','-r','/ibtc/verified:=/ibtc_test/verified',
 '-r','/ibtc/candidate_pose:=/ibtc_test/candidate_pose','-r','/ibtc/verified_pose:=/ibtc_test/verified_pose',
 '-r','/ibtc/reference_from_odom:=/ibtc_test/reference_from_odom',
 '-r','/ibtc/reference_cloud:=/ibtc_test/reference_cloud'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
connections=[]
def stream(directory,suffix,kind):
    c=sqlite3.connect('file:'+str(next(directory.glob('*.db3')))+'?mode=ro',uri=True);connections.append(c)
    tid=c.execute('SELECT id FROM topics WHERE name LIKE ?',('%'+suffix,)).fetchone()[0]
    for stamp,data in c.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,)):
        yield stamp*1e-9,kind,data
poses=np.loadtxt(query/'sensor_time_poses.txt')
events=heapq.merge(stream(raw,'image_raw',1),stream(query/'outputs','cloud_effected',2),((row[0],0,row) for row in poses))
try:
    until=time.monotonic()+5
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.1)
    begin=poses[0,0];wall=time.monotonic();last=wall
    with trajectory.open('a') as f:
        for stamp,kind,data in events:
            if stamp<begin:continue
            target=wall+(stamp-begin)/2
            while time.monotonic()<target:
                rclpy.spin_once(node,timeout_sec=min(.05,max(0,target-time.monotonic())))
                if proc.poll() is not None:raise RuntimeError('Online node exited: '+str(out))
            if kind==0:f.write(' '.join(map(str,data))+'\n');f.flush()
            elif kind==1:imagepub.publish(deserialize_message(data,Image))
            else:cloudpub.publish(deserialize_message(data,PointCloud2))
            rclpy.spin_once(node,timeout_sec=0)
            if time.monotonic()-last>15:
                print('REPLAY',round(stamp-begin,1),'status',statuses[-1]['state'] if statuses else 'none',flush=True);last=time.monotonic()
    until=time.monotonic()+12
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.1)
    report={'directory':str(out),'states':{state:sum(s['state']==state for s in statuses) for state in set(s['state'] for s in statuses)},'verified_messages':sum(flags),'last_verified_flag':flags[-1] if flags else None,'handoff_states':sorted(set(x['state'] for x in handoff)),'diagnostics':statuses}
    (out/'report.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='diagnostics'},indent=2),flush=True)
finally:
    import os
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    log.close()
    if localizer and localizer.poll() is None:
        os.killpg(localizer.pid,signal.SIGINT)
        try:localizer.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(localizer.pid,signal.SIGKILL);localizer.wait()
    if local_log:local_log.close()
    for c in connections:c.close()
    node.destroy_node();rclpy.shutdown()
