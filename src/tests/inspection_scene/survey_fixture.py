#!/usr/bin/env python3
"""Build a stationary room raw bag for deterministic C++-publisher replay tests."""
from pathlib import Path
import tempfile,time,json,shutil,yaml,os,math
import rosbag2_py,numpy as np
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2,PointField,Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import UInt64MultiArray,MultiArrayLayout,MultiArrayDimension
from px4_msgs.msg import VehicleLocalPosition
scene=Path(tempfile.mkdtemp(prefix='survey_fixture_'))/'room';folder=scene/'recordings/fixture';folder.mkdir(parents=True)
shutil.copy2(str(Path(__file__).resolve().parents[2]/'px4_slam_cpp/config/fastlio_sim.yaml'),folder/'fastlio.yaml')
types={'/rplidar_ros/out':'sensor_msgs/msg/PointCloud2','/sim/imu':'sensor_msgs/msg/Imu','/ego/odom':'nav_msgs/msg/Odometry','/odom/reference_state':'std_msgs/msg/UInt64MultiArray','/tf_static':'tf2_msgs/msg/TFMessage','/scene_test/fmu/out/vehicle_local_position_v1':'px4_msgs/msg/VehicleLocalPosition'}
w=rosbag2_py.SequentialWriter();w.open(rosbag2_py.StorageOptions(uri=str(folder/'bag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
stats={t:{'type':k,'count':0} for t,k in types.items()}
q={'history':1,'depth':200,'reliability':1,'durability':2,'liveliness':1,'liveliness_lease_duration':{'sec':9223372036,'nsec':854775807},'deadline':{'sec':9223372036,'nsec':854775807},'lifespan':{'sec':9223372036,'nsec':854775807},'avoid_ros_namespace_conventions':False}
for t,k in types.items():
 offer=dict(q,durability=1 if t=='/tf_static' else 2)
 w.create_topic(rosbag2_py.TopicMetadata(name=t,type=k,serialization_format='cdr',offered_qos_profiles=yaml.safe_dump([offer])))
points=[]
for a in np.arange(-6,6.01,.25):
 for b in np.arange(-6,6.01,.25):points.append((a,b,-1.08))
 for z in np.arange(0,5.01,.25):points.extend([(a,-6,z-1.08),(a,6,z-1.08),(-6,a,z-1.08),(6,a,z-1.08)])
data=np.column_stack((np.asarray(points,dtype='<f4'),np.ones(len(points),dtype='<f4'))).astype('<f4')
mb01a = os.environ.get('EGO_SURVEY_FIXTURE_VEHICLE_MODEL') == 'MB-01A'
if mb01a:
 from px4_slam_cpp_launch import model_mount
 mount=model_mount('MB-01A')['base_to_fastlio_body'];pitch=mount[4]
 x=data[:,0].copy()-mount[0];z=data[:,2].copy()
 data[:,0]=math.cos(pitch)*x-math.sin(pitch)*z
 data[:,2]=math.sin(pitch)*x+math.cos(pitch)*z
cloud=PointCloud2(height=1,width=len(points),is_dense=True,is_bigendian=False,point_step=16,row_step=16*len(points),fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(['x','y','z','intensity'])],data=data.tobytes());cloud.header.frame_id='mid360s'
imu=Imu();imu.header.frame_id='mid360s';imu.orientation.w=1.;imu.linear_acceleration.z=9.81
if mb01a:
 imu.orientation.w=math.cos(pitch/2);imu.orientation.y=math.sin(pitch/2)
 imu.linear_acceleration.x=-9.81*math.sin(pitch);imu.linear_acceleration.z=9.81*math.cos(pitch)
odom=Odometry();odom.header.frame_id='ego_map';odom.child_frame_id='base_link';odom.pose.pose.orientation.w=1.;odom.pose.pose.position.z=1.
for i in (0,7,14):odom.pose.covariance[i]=.04;odom.twist.covariance[i]=.04
for i in (21,28,35):odom.pose.covariance[i]=.0004;odom.twist.covariance[i]=.0004
transform=TransformStamped();transform.header.frame_id='base_link';transform.child_frame_id='mid360s';transform.transform.translation.z=.08;transform.transform.rotation.w=1.
# Exercise recovery of MB hardware data captured with old flat TF/metadata.
if mb01a and os.environ.get('EGO_SURVEY_FIXTURE_STALE_MOUNT') != '1':
 transform.transform.translation.x=mount[0]
 transform.transform.rotation.w=math.cos(pitch/2);transform.transform.rotation.y=math.sin(pitch/2)
def put(topic,m,ns):
 if hasattr(m,'header'):m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9
 w.write(topic,serialize_message(m),ns);s=stats[topic];s['count']+=1;s.setdefault('first_stamp_ns',ns);s['last_stamp_ns']=ns
 if topic=='/rplidar_ros/out':s['nonempty']=s['count']
position=VehicleLocalPosition();position.xy_global=position.z_global=True;position.ref_timestamp=1;position.ref_lat=47.;position.ref_lon=8.;position.ref_alt=500.
heading_reset = os.environ.get('EGO_SURVEY_FIXTURE_HEADING_RESET') == '1'
for i in range(1600):
 reset = heading_reset and i >= 600
 odom.pose.pose.orientation.w=math.cos(.1 if reset else 0.);odom.pose.pose.orientation.z=math.sin(.1 if reset else 0.)
 position.heading_reset_counter=1 if reset else 0;position.delta_heading=-.2 if reset else 0.
 ns=1000000000000+i*5000000
 if i==0:put('/tf_static',TFMessage(transforms=[transform]),ns)
 put('/sim/imu',imu,ns)
 put('/ego/odom',odom,ns)
 put('/odom/reference_state',UInt64MultiArray(layout=MultiArrayLayout(dim=[MultiArrayDimension(label="px4_reference_v1",size=4,stride=4)]),data=[ns,1 if reset else 0,ns//1000,ns//1000]),ns)
 if i%10==0:
  put('/rplidar_ros/out',cloud,ns);put('/scene_test/fmu/out/vehicle_local_position_v1',position,ns)
w.close()
manifest={'schema':1,'complete':True,'px4_namespace':'scene_test','lidar_topic':'/rplidar_ros/out','imu_topic':'/sim/imu','topics':stats,'clock_resets':0,'reference_resets':1 if heading_reset else 0,'px4_reference':dict(valid=True,lat=47.,lon=8.,alt=500.),'reference_pose_assist':True}
(folder/'recording.json').write_text(json.dumps(manifest));(scene/'latest_recording.json').write_text(json.dumps({'directory':str(folder)}));print(scene)
