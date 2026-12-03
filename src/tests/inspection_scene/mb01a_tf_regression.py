#!/usr/bin/env python3
"""Read production static TF in an isolated domain; never owns flight control."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '227' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    os.execve(sys.executable,[sys.executable,str(Path(__file__).resolve())],dict(os.environ,ROS_DOMAIN_ID='227',ROS_LOCALHOST_ONLY='1'))
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener

def vector(t):return [t.transform.translation.x,t.transform.translation.y,t.transform.translation.z]
def rotate(t,v):
    q=t.transform.rotation;x,y,z,w=q.x,q.y,q.z,q.w
    r=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
       [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
       [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    return [sum(r[i][j]*v[j] for j in range(3)) for i in range(3)]
def close(a,b):assert all(abs(x-y)<1e-8 for x,y in zip(a,b)),(a,b)

folder=Path(tempfile.mkdtemp(prefix='mb01a_tf_'));log=(folder/'launch.log').open('w')
process=subprocess.Popen(['ros2','launch','px4_slam_cpp','CPP_dynamic_tf.launch.py',
    'vehicle_model:=MB-01A','use_sim_time:=false','publish_sensor_clock:=false'],
    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
node=None
try:
    rclpy.init();node=rclpy.create_node('mb01a_tf_test');buffer=Buffer();listener=TransformListener(buffer,node)
    deadline=time.monotonic()+20
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
        if process.poll() is not None:raise RuntimeError((folder/'launch.log').read_text())
        if all(buffer.can_transform('base_link',frame,Time()) for frame in ('mid360s','mid360s::mid360s','mono_rgb_optical_frame')):break
    lidar=buffer.lookup_transform('base_link','mid360s',Time())
    alias=buffer.lookup_transform('base_link','mid360s::mid360s',Time())
    optical=buffer.lookup_transform('base_link','mono_rgb_optical_frame',Time())
    close(vector(lidar),[.08,0,.08]);close(vector(alias),vector(lidar));close(vector(optical),[.112,0,.02])
    pitch=.122173048;forward=[math.cos(pitch),0,-math.sin(pitch)]
    close(rotate(lidar,[1,0,0]),forward);close(rotate(alias,[1,0,0]),forward)
    close(rotate(optical,[0,0,1]),[1,0,0]);close(rotate(optical,[1,0,0]),[0,-1,0])
    relative=buffer.lookup_transform('mono_rgb_optical_frame','mid360s',Time())
    close(vector(relative),[0,-.06,-.032])
    close(rotate(relative,[1,0,0]),[0,math.sin(pitch),math.cos(pitch)])
    frames=buffer.all_frames_as_yaml();assert 'mr20_' not in frames
    result={'base_to_lidar_xyz':vector(lidar),'lidar_forward_in_base':rotate(lidar,[1,0,0]),'base_to_optical_xyz':vector(optical),'optical_to_lidar_xyz':vector(relative),'phantom_radar_frames':False}
    (folder/'transforms.json').write_text(json.dumps(result,indent=2)+'\n')
    print('PASS live MB-01A TF, scoped alias, 7deg downward axis, optical frame and disabled absent radar frames',json.dumps(result),flush=True)
finally:
    if process.poll() is None:
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=5)
    if node is not None:node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    log.close()
    print('TF evidence:',folder,flush=True)
