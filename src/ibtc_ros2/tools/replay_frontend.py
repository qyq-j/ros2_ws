"""Isolated FAST-LIVO2 replay. Never edits frontend source or original bags.
Output timestamps remain processing ROS time; audit before downstream use.
"""
import argparse
import json
import os
import pathlib
import signal
import subprocess
import time
import shutil
import yaml
import rclpy
import rosbag2_py
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message

p=argparse.ArgumentParser();p.add_argument('role',choices=['reference','query']);p.add_argument('--rate',type=float,default=1.0);a=p.parse_args()
ws=pathlib.Path.home() / 'indoor_uav_ws'
cfg=yaml.safe_load((ws/'src/ibtc_ros2/test_sessions.yaml').read_text())
original=pathlib.Path(cfg[a.role+'_bag'])
bag=ws/'datasets/ibtc/derived'/(original.parent.name+'_sensor_time')
out=ws/'datasets/ibtc/derived'/(original.parent.name+'_frontend_'+time.strftime('%Y%m%d_%H%M%S'))
out.mkdir();ns='/ibtc_replay_'+a.role
parameters=yaml.safe_load((original.parent/'calibration/sim.yaml').read_text())['/laserMapping']['ros__parameters']
parameters.update(yaml.safe_load((original.parent/'calibration/camera_sim.yaml').read_text())['/laserMapping']['ros__parameters'])
parameters['use_sim_time']=True
parameters['pcd_save']['pcd_save_en']=False
parameters['pcd_save']['colmap_output_en']=False
parameters['extrin_calib']['Pcl']=[0.0,-0.06,-0.112]
parameters['evo']['pose_output_en']=True
parameters['evo']['seq_name']=out.name
(ws/'src/FASTLIO2_ROS2/fast_livo/Log/result').mkdir(parents=True,exist_ok=True)
param_file=out/'parameters.yaml';param_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
inputs=['/rplidar_ros/out','/sim/imu','/sim_camera/rgb/image_raw','/sim_camera/rgb/camera_info']
outputs={'/aft_mapped_to_init':'nav_msgs/msg/Odometry','/cloud_effected':'sensor_msgs/msg/PointCloud2','/cloud_registered':'sensor_msgs/msg/PointCloud2','/rgb_img':'sensor_msgs/msg/Image'}
other=['/tf','/tf_static','/clock','/path','/Laser_map','/cloud_visual_sub_map_before','/planner_normal','/voxels','/dyn_obj','/dyn_obj_removed','/dyn_obj_dbg_hist','/mavros/vision_pose/pose','/LIVO2/imu_propagate','/planes','/visualization_marker']
remaps=[]
for topic in inputs+list(outputs)+other:remaps+=['-r',topic+':='+ns+topic]
env=os.environ.copy();env['ROS_DOMAIN_ID']='20'
rclpy.init();node=rclpy.create_node('ibtc_replay_capture_'+a.role)
writer=rosbag2_py.SequentialWriter();writer.open(rosbag2_py.StorageOptions(uri=str(out/'outputs'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
counts={};subscriptions=[];stamps={};proc=None;player=None
for topic,typ in outputs.items():
    name=ns+topic;counts[topic]=0;stamps[topic]=[]
    writer.create_topic(rosbag2_py.TopicMetadata(name=name,type=typ,serialization_format='cdr'))
    def cb(msg,topic=topic,name=name):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        writer.write(name,serialize_message(msg),stamp)
        counts[topic]+=1;stamps[topic].append(stamp)
    subscriptions.append(node.create_subscription(get_message(typ),name,cb,50))
try:
    with (out/'frontend.log').open('w') as log,(out/'player.log').open('w') as plog:
        proc=subprocess.Popen(['ros2','run','fast_livo','fastlivo_mapping','--ros-args','-r','__node:=ibtc_replay_frontend_'+a.role,'--params-file',str(param_file)]+remaps,stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        start=time.monotonic()
        while time.monotonic()-start<3:
            rclpy.spin_once(node,timeout_sec=.1)
        playback=['ros2','bag','play',str(bag),'--rate',str(a.rate),'--clock','200','--disable-keyboard-controls','--remap']+[t+':='+ns+t for t in inputs+['/clock']]
        player=subprocess.Popen(playback,stdout=plog,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        last=time.monotonic();deadline=last+600/a.rate
        while player.poll() is None and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if proc.poll() is not None:raise RuntimeError('Frontend exited; inspect frontend.log')
            if time.monotonic()-last>15:
                print(json.dumps(counts),flush=True);last=time.monotonic()
        if player.poll() is None:raise RuntimeError('Replay timed out')
        end=time.monotonic()+3
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        print('OUTPUT',out,counts,flush=True)
finally:
    for child in [player,proc]:
        if child is not None and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
    (out/'summary.json').write_text(json.dumps({'counts':counts,'header_stamps_ns':stamps,'namespace':ns,'rate':a.rate},indent=2))
    trajectory=ws/'src/FASTLIO2_ROS2/fast_livo/Log/result'/(out.name+'.txt')
    if trajectory.exists():shutil.copy2(trajectory,out/'sensor_time_poses.txt')
    del writer
    node.destroy_node();rclpy.shutdown()
if counts['/aft_mapped_to_init']==0:raise SystemExit('FAIL: no replay odometry')
