#!/usr/bin/env python3
"""Actual launch + synthetic FAST-LIVO inputs in a private domain; no flight."""
import os,sys,tempfile,subprocess,time,json,signal
from pathlib import Path
import numpy as np,yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image,PointCloud2,PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory,get_package_prefix
from cv_bridge import CvBridge
assert os.environ.get('ROS_DOMAIN_ID') not in [None,'0','20']
ws=Path.home()/'indoor_uav_ws';sys.path.insert(0,str(Path(get_package_prefix('ibtc_ros2'))/'lib/ibtc_ros2'))
from model_calibration import calibration
Rci,tci=calibration(ws,'MB-01A');share=Path(get_package_share_directory('fast_livo'))
cam=yaml.safe_load((share/'config/camera_sim.yaml').read_text())['/laserMapping']['ros__parameters']['camera']
root=Path(tempfile.mkdtemp(prefix='gs_capture_test.'));session=root/'capture';processes=[];handles=[]
rclpy.init();n=Node('laserMapping');bridge=CvBridge()
params={'common.img_en':1,'common.img_topic':'/sim_camera/rgb/image_raw','publish.btc_inputs_en':True,
 'extrin_calib.Rcl':Rci.ravel().tolist(),'extrin_calib.Pcl':tci.tolist(),'extrin_calib.extrinsic_R':np.eye(3).ravel().tolist(),'extrin_calib.extrinsic_T':[0.,0.,0.],
 'time_offset.img_time_offset':0.,'time_offset.exposure_time_init':0.}
params.update({'camera.'+k:v for k,v in cam.items()})
for k,v in params.items():n.declare_parameter(k,v)
state={};sub=n.create_subscription(String,'/gs/capture/status',lambda x:state.update(json.loads(x.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
pubs={'image':n.create_publisher(Image,'/sim_camera/rgb/image_raw',10),'odom':n.create_publisher(Odometry,'/btc/odom',10),'cloud':n.create_publisher(PointCloud2,'/btc/body_cloud',10)}
def pump(t,condition=None):
 end=time.monotonic()+t
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.01)
  if condition and condition():return True
 return bool(condition and condition())
def start(folder):
 state.clear();f=open(root/(folder.name+'.log'),'w');handles.append(f)
 p=subprocess.Popen(['ros2','launch','uav_3dgs','capture.launch.py','session_dir:='+str(folder),'max_frames:=100'],stdout=f,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p)
 return p
def send(i,t,error=0.):
 ns=round(t*1e9)
 image=bridge.cv2_to_imgmsg(np.full((360,640,3),[20,100,200],np.uint8),'bgr8');image.header.stamp.sec=(ns+round(error*1e9))//1000000000;image.header.stamp.nanosec=(ns+round(error*1e9))%1000000000
 o=Odometry();o.header.stamp.sec=ns//1000000000;o.header.stamp.nanosec=ns%1000000000;o.header.frame_id='camera_init';o.child_frame_id='fastlivo_body';o.pose.pose.position.x=i*.2;o.pose.pose.orientation.w=1.
 uv=np.array([[u,v,4.] for u in np.linspace(-1,1,20) for v in np.linspace(-.6,.6,15)])
 xyz=((uv-tci)@Rci).astype('<f4')
 c=PointCloud2();c.header.stamp.sec=ns//1000000000;c.header.stamp.nanosec=ns%1000000000;c.header.frame_id='fastlivo_body';c.width=len(xyz);c.height=1;c.point_step=12;c.row_step=len(xyz)*12;c.fields=[PointField(name=k,offset=j*4,datatype=7,count=1) for j,k in enumerate(['x','y','z'])];c.data=xyz.tobytes()
 for k,m in [('cloud',c),('image',image),('odom',o)]:pubs[k].publish(m);pump(.025)
 pump(.04)
def stop_service():
 c=n.create_client(Trigger,'/gs/capture/stop');assert pump(4,c.service_is_ready)
 f=c.call_async(Trigger.Request());assert pump(4,f.done);assert f.result().success,f.result().message;n.destroy_client(c)
def kill(p):
 p.send_signal(signal.SIGINT);p.wait(timeout=8);pump(.3)
try:
 p=start(session);assert pump(8,lambda:state.get('frontend_verified')),(state,(root/'capture.log').read_text())
 for i in range(22):send(i,100+i*.5)
 assert pump(3,lambda:state.get('frames')==22),state
 # A 30 ms image/pose mismatch must not produce a matched view.
 send(22,111.,.03);send(23,111.5)
 assert pump(3,lambda:state.get('frames')==23),state
 stop_service();kill(p)
 for topic in ['/fmu/in/vehicle_command','/fmu/in/trajectory_setpoint']:assert not n.get_publishers_info_by_topic(topic)
 cmd=['ros2','run','uav_3dgs','prepare',str(session),'--output',str(root/'dataset')]
 r=subprocess.run(cmd,text=True,capture_output=True);assert r.returncode==0,r.stdout+r.stderr
 audit=json.loads((root/'dataset/dataset_audit.json').read_text());assert audit['images']==23 and audit['seed_points']>=100,audit
 assert len(list((root/'dataset/images').glob('*.png')))==23
 # Existing output must never be replaced.
 r2=subprocess.run(cmd,text=True,capture_output=True);assert r2.returncode!=0
 # Wrong runtime calibration must be refused before saving data.
 n.set_parameters([Parameter('camera.cam_fx',value=319.)]);p=start(root/'bad_calibration')
 assert pump(8,lambda:state.get('state')=='FAULT'),state
 assert state.get('frames')==0;kill(p)
 n.set_parameters([Parameter('camera.cam_fx',value=320.)]);p=start(root/'backwards')
 assert pump(8,lambda:state.get('frontend_verified'));send(0,200);send(1,199)
 assert pump(3,lambda:state.get('state')=='FAULT'),state;kill(p)
 print(json.dumps(dict(calibration_guard=True,matched_views=23,timestamp_mismatch_rejected=True,backwards_time_rejected=True,no_flight_publishers=True,prepare_colmap=True,no_overwrite=True,logs=str(root)),indent=2))
finally:
 for p in processes:
  if p.poll() is None:
   p.send_signal(signal.SIGINT)
   try:p.wait(timeout=8)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
 for h in handles:h.close()
 n.destroy_node();rclpy.try_shutdown()
