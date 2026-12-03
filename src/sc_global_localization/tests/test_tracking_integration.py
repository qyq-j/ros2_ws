#!/usr/bin/env python3
"""Isolated ROS integration test; publishes no flight commands or production topics."""
import json,os,signal,subprocess,tempfile,time,sys
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Bool,Header,Empty
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2,PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from nav_msgs.msg import Odometry
PREFIX='/sc_handoff_test'
BOUNDED='--bounded-reacquisition' in sys.argv
with tempfile.TemporaryDirectory(prefix='sc_handoff_test_') as directory:
 d=Path(directory);rng=np.random.default_rng(2);base=rng.uniform([-3,-2,0],[3,2,3],(4500,3))
 for side in range(6):
  mask=np.arange(len(base))%6==side;axis=side//2;base[mask,axis]=([-3,-2,0][axis] if side%2==0 else [3,2,3][axis])
 offset=np.array([2.,-1.,.5]);target=base+offset
 with open(d/'map.pcd','wb') as f:
  f.write(f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(target)}\nHEIGHT 1\nPOINTS {len(target)}\nDATA binary\n'.encode());f.write(np.column_stack([target,np.zeros(len(target))]).astype('<f4').tobytes())
 topic_names=['/sc/search_enabled','/sc/global_offset','/sc/reset_search','/localization/status','/localization/mode','/localization/initial_offset','/localization/reset','/localization/current_pose','/localization/map_to_odom']
 remaps=[]
 for name in topic_names:remaps+=['-r',name+':='+PREFIX+name]
 commands=[['ros2','run','sc_global_localization','localizer_tracking_node','--ros-args','-r','__node:=test_localizer_tracking','-p','map_pcd:='+str(d/'map.pcd'),'-p','cloud_topic:='+PREFIX+'/cloud','-p','odom_topic:='+PREFIX+'/odom','-p','publish_tf:=false','-p',f'enable_bounded_reacquisition:={str(BOUNDED).lower()}']+remaps,
 ['ros2','run','sc_global_localization','localization_coordinator','--ros-args','-r','__node:=test_coordinator','-p','odom_topic:='+PREFIX+'/odom']+remaps]
 logs=[open(d/f'process_{i}.log','w') for i in range(2)];procs=[subprocess.Popen(c,stdout=logs[i],stderr=subprocess.STDOUT) for i,c in enumerate(commands)]
 rclpy.init();n=Node('test_handoff_probe');qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 state={'mode':None,'health':None,'control':None,'pose':None};subs=[]
 for topic,key in [('/localization/mode','mode'),('/localization/status','health')]:
  subs.append(n.create_subscription(String,PREFIX+topic,lambda m,k=key:state.update({k:json.loads(m.data)}),qos))
 subs.append(n.create_subscription(Bool,PREFIX+'/sc/search_enabled',lambda m:state.update(control=m.data),qos))
 subs.append(n.create_subscription(PoseStamped,PREFIX+'/localization/current_pose',lambda m:state.update(pose=m),10))
 cloud=n.create_publisher(PointCloud2,PREFIX+'/cloud',10);odom=n.create_publisher(Odometry,PREFIX+'/odom',10);seed=n.create_publisher(PoseStamped,PREFIX+'/sc/global_offset',10)
 reset=n.create_publisher(Empty,PREFIX+'/localization/reset',10)
 fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(['x','y','z','intensity'])]
 started=time.monotonic();last_pub=0.;pos=np.zeros(3);cloud_shift=np.zeros(3);poses={};report={}
 def spin(duration,publish=True,until=None):
  global last_pub,pos
  stop=time.monotonic()+duration
  while time.monotonic()<stop:
   now=time.monotonic()
   if publish and now-last_pub>=.1:
    pos=np.array([.15*(now-started),.02*(now-started),0]);stamp=n.get_clock().now().to_msg();key=stamp.sec*1000000000+stamp.nanosec;poses[key]=pos.copy()
    o=Odometry();o.header=Header(stamp=stamp,frame_id='test_odom');o.child_frame_id='body';o.pose.pose.position.x=float(pos[0]);o.pose.pose.position.y=float(pos[1]);o.pose.pose.orientation.w=1.
    c=create_cloud(Header(stamp=stamp,frame_id='body'),fields,np.column_stack([base-pos+cloud_shift,np.zeros(len(base))]).astype(np.float32));cloud.publish(c);odom.publish(o);last_pub=now
   rclpy.spin_once(n,timeout_sec=.02)
   if until and until():return True
  return False
 def handoff():
  m=PoseStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.pose.position.x=2.;m.pose.position.y=-1.;m.pose.position.z=.5;m.pose.orientation.w=1.;seed.publish(m)
 try:
  assert spin(8,until=lambda:state['health'] is not None and state['health']['input_age_seconds']>=0),'localizer not ready'
  assert state['control'] is True,'search must start enabled'
  handoff()
  assert spin(10,until=lambda:state['mode'] and state['mode']['state']=='TRACKING' and state['control'] is False),str(state)
  assert state['control'] is False,'global search not paused'
  spin(2)
  m=state['pose'];key=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
  expected=offset+poses[key];actual=np.array([m.pose.position.x,m.pose.position.y,m.pose.position.z]);error=float(np.linalg.norm(actual-expected));assert error<.15,error
  report['moving_pose_error_m']=error;report['first_handoff_state']=state['mode']['state']
  assert spin(5,publish=False,until=lambda:state['mode']['state']=='RECOVERING' and state['control'] is True),'no recovery on stale input'
  assert state['control'] is True,'search not resumed';report['stale_recovery']=True
  assert spin(3,until=lambda:state['health']['input_age_seconds']>=0 and state['health']['input_age_seconds']<1),'no resumed inputs'
  handoff()
  assert spin(10,until=lambda:state['mode']['state']=='TRACKING' and state['health']['seed_id']>=2 and state['control'] is False),str(state)
  report['second_handoff_seed_id']=state['health']['seed_id'];report['second_search_paused']=state['control'] is False
  cloud_shift=np.array([100.,0,0])
  assert spin(8,until=lambda:state['health']['state']=='LOST' and state['mode']['state']=='RECOVERING' and state['control'] is True),'failed alignments did not trigger recovery'
  report['failed_alignment_recovery']=True
  cloud_shift=np.zeros(3)
  if BOUNDED:
   assert spin(5,until=lambda:state['health']['recovery_confirmations']==1),'first bounded confirmation missing'
   state['pose']=None
   assert spin(5,until=lambda:state['health']['recovery_confirmations']==2),'second bounded confirmation missing'
   assert state['pose'] is None and state['control'] is True and state['health']['state']=='LOST'
   cloud_shift=np.array([100.,0,0])
   assert spin(5,until=lambda:state['health']['recovery_confirmations']==0),'failed ICP did not clear confirmations'
   assert state['pose'] is None and state['health']['state']=='LOST'
   cloud_shift=np.zeros(3)
   assert spin(10,until=lambda:state['mode']['state']=='TRACKING' and state['control'] is False),str(state)
   assert state['health']['recovery_verified'] and state['health']['seed_id']==2
   report['bounded_recovery_verified']=True
  else:
   spin(.5);handoff()
   assert spin(10,until=lambda:state['mode']['state']=='TRACKING' and state['health']['seed_id']>=3 and state['control'] is False),'failed to track after geometric-loss recovery'
   report['third_handoff_seed_id']=state['health']['seed_id']
  reset.publish(Empty())
  assert spin(4,until=lambda:state['control'] is True and state['mode']['state']=='RECOVERING' and state['health']['initialized'] is False),'manual reset did not invalidate localization'
  report['manual_reset_invalidates_pose']=True
  print(json.dumps(report,indent=2))
 finally:
  for p in procs:
   if p.poll() is None:p.send_signal(signal.SIGINT)
  for p in procs:
   try:p.wait(timeout=3)
   except subprocess.TimeoutExpired:p.kill();p.wait()
  for f in logs:f.close()
  for i,p in enumerate(procs):
   if p.returncode not in [0,-2,130]:print((d/f'process_{i}.log').read_text()[-3000:])
  n.destroy_node();rclpy.try_shutdown()
