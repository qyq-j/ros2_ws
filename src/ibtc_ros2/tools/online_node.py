#!/usr/bin/env python3
"""Diagnostic online iBTC. No TF, flight control or localizer handoff.

Uses native EVO sensor-time trajectory to avoid changing FAST-LIVO2 source.
The trajectory file must belong to this frontend run and must not be reused.
"""
import collections
import csv
import io
import json
import pathlib
import shutil
import subprocess
import tempfile
import threading
import time
import traceback
import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import String, Bool, Header
from ament_index_python.packages import get_package_prefix
from model_calibration import calibration
from nav_msgs.msg import Odometry
from interface.srv import Relocalize, IsValid


class Online(Node):
    def __init__(self):
        super().__init__('ibtc_online_test')
        ws=pathlib.Path.home()/'indoor_uav_ws'
        def param(k,v):return self.declare_parameter(k,v).value
        self.pose_path=pathlib.Path(param('trajectory_file',''))
        if not str(self.pose_path) or self.pose_path==pathlib.Path('.'):
            raise ValueError('trajectory_file must be the current FAST-LIVO2 EVO file')
        reference=pathlib.Path(param('reference_manifest',str(ws/'datasets/ibtc/derived/reference_20261102_175923_frontend_20261103_091557/offline/frames.txt')))
        config=param('descriptor_config',str(ws/'external/iBTC/iBTC/config/config_avia_drone.yaml'))
        if not reference.is_file():raise ValueError('Reference manifest missing')
        metadata=reference.parent/'manifest.json'
        self.geometry_only=metadata.exists() and json.loads(metadata.read_text()).get('mode')=='geometry_only_BTC_ICP'
        self.window=float(param('window_seconds',2.0))
        self.retain_queries=max(0,min(100,int(param('retain_queries',10))))
        self.vehicle_model=param('vehicle_model','MB-01A')
        self.Rci,self.tci=calibration(ws,self.vehicle_model)
        self.pending_poses=collections.deque();self.pending_clouds=collections.deque()
        self.sync_fault=False;self.last_window_end=None;self.paired_count=0
        self.enable_handoff=param('enable_handoff',False)
        self.seed_client=self.create_client(Relocalize,'/ibtc_localizer/relocalize')
        self.check_client=self.create_client(IsValid,'/ibtc_localizer/relocalize_check')
        self.handoff_state='IDLE';self.handoff_future=None;self.handoff_deadline=0.;self.handoff_transform=None
        self.handoff_pub=self.create_publisher(String,'/ibtc/handoff_status',10)
        self.body_pub=self.create_publisher(PointCloud2,'/ibtc/body_cloud',20)
        self.odom_pub=self.create_publisher(Odometry,'/ibtc/odom',20)
        self.max_age=float(param('max_result_age',8.0))
        self.map_frame=param('reference_frame','ibtc_reference')
        self.expected_cloud_frame=param('cloud_frame','camera_init')
        self.cloud_input=param('cloud_input','raw_sensor')
        if self.cloud_input!='raw_sensor' and self.pose_path.exists() and self.pose_path.stat().st_size:
            raise ValueError('Ordered world-cloud mode requires a fresh trajectory; raw_sensor supports independent restart')
        self.work=pathlib.Path(tempfile.mkdtemp(prefix='ibtc_online_'))
        self.results=self.work/'results.csv';self.log=(self.work/'matcher.log').open('w')
        exe=pathlib.Path(get_package_prefix('ibtc_ros2'))/'lib/ibtc_ros2/ibtc_offline_eval'
        self.matcher=subprocess.Popen([str(exe),config,str(reference),'-',str(self.results)],stdin=subprocess.PIPE,text=True,stdout=self.log,stderr=subprocess.STDOUT)
        self.status_pub=self.create_publisher(String,'/ibtc/status',10)
        self.valid_pub=self.create_publisher(Bool,'/ibtc/verified',10)
        self.pose_pub=self.create_publisher(PoseStamped,'/ibtc/candidate_pose',10)
        self.verified_pub=self.create_publisher(PoseStamped,'/ibtc/verified_pose',10)
        self.transform_pub=self.create_publisher(TransformStamped,'/ibtc/reference_from_odom',10)
        self.reference_pub=self.create_publisher(PointCloud2,'/ibtc/reference_cloud',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_reference(reference)
        self.create_timer(2.0,lambda:self.reference_pub.publish(self.reference_message))
        self.images=collections.deque(maxlen=100);self.clouds=collections.deque(maxlen=60)
        self.poses=collections.deque(maxlen=1000);self.pose_offset=0;self.file_identity=None
        self.history=collections.deque(maxlen=8);self.busy=False;self.done=collections.deque()
        self.last_image=None;self.last_input=time.monotonic();self.last_verified=0.;self.last_status=''
        self.sequence=0;self.closed=False;self.worker=None
        self.create_subscription(Image,param('image_topic','/sim_camera/rgb/image_raw'),self.image,5)
        self.create_subscription(PointCloud2,param('cloud_topic','/rplidar_ros/out' if self.cloud_input=='raw_sensor' else '/cloud_effected'),self.cloud,5 if self.cloud_input=='raw_sensor' else 100)
        self.create_timer(.1,self.tick)
        self.last_launch=time.monotonic()
        self.status('WAITING','Reference database loading; waiting for raw image, cloud and sensor-time trajectory',work=str(self.work))

    def status(self,state,detail,**extra):
        self.status_pub.publish(String(data=json.dumps(dict(state=state,detail=detail,mode='BTC_ICP' if self.geometry_only else 'iBTC_ICP',**extra))))
        if state!=self.last_status:self.get_logger().info(state+': '+detail);self.last_status=state

    def publish_reference(self,manifest):
        # This manifest is the exported iBTC reference, not the separate PGO map.
        chunks=[]
        with manifest.open() as stream:
            while True:
                line=stream.readline()
                if not line:break
                path,n=line.split()
                with open(path,'rb') as f:
                    header=[]
                    while True:
                        h=f.readline()
                        if not h:raise ValueError('Invalid reference PCD')
                        header.append(h.strip())
                        if h.startswith(b'DATA '):break
                    if b'DATA binary' not in header or b'FIELDS x y z intensity' not in header:
                        raise ValueError('Reference visualization requires exported XYZ-intensity binary PCD')
                    xyz=np.frombuffer(f.read(),dtype='<f4').reshape(-1,4)[:,:3]
                    _,idx=np.unique(np.floor(xyz/.3).astype(np.int32),axis=0,return_index=True);chunks.append(xyz[idx])
                for _ in range(int(n)):stream.readline()
        xyz=np.concatenate(chunks);_,idx=np.unique(np.floor(xyz/.3).astype(np.int32),axis=0,return_index=True)
        header=Header();header.frame_id=self.map_frame
        self.reference_message=point_cloud2.create_cloud_xyz32(header,xyz[idx].tolist())
        self.reference_pub.publish(self.reference_message)
        self.local_map=self.work/'reference.pcd'
        with self.local_map.open('wb') as f:
            points=xyz[idx]
            f.write(f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n'.encode())
            f.write(np.column_stack((points,np.zeros(len(points)))).astype('<f4').tobytes())

    @staticmethod
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def reset(self):
        self.images.clear();self.clouds.clear();self.poses.clear();self.history.clear()
        self.last_verified=0.;self.sequence+=1000000
        self.pending_poses.clear();self.pending_clouds.clear();self.sync_fault=True
        self.handoff_state='RESTART_REQUIRED'

    def image(self,m):
        t=self.stamp(m)
        if self.last_image is not None and t<self.last_image:self.reset()
        self.last_image=t;self.last_input=time.monotonic()
        # Four raw images per 2 s window; keep no annotated display images.
        if not self.images or t-self.images[-1][0]>=self.window/4-.001:self.images.append((t,m))

    def cloud(self,m):
        if self.cloud_input!='raw_sensor' and m.header.frame_id!=self.expected_cloud_frame:
            self.status('FRAME_ERROR','Cloud frame mismatch',received=m.header.frame_id);return
        if len(self.pending_clouds)>=100:self.sync_fault=True;return
        self.pending_clouds.append(m)

    def read_poses(self):
        if not self.pose_path.exists():return
        stat=self.pose_path.stat();identity=(stat.st_dev,stat.st_ino)
        if self.file_identity is not None and (identity!=self.file_identity or stat.st_size<self.pose_offset):
            self.reset();self.pose_offset=0
        self.file_identity=identity
        with self.pose_path.open() as f:
            f.seek(self.pose_offset)
            while True:
                before=f.tell();line=f.readline()
                if not line or not line.endswith('\n'):self.pose_offset=before;break
                try:
                    values=np.array([float(x) for x in line.split()])
                    if len(values)!=8 or not np.isfinite(values).all():continue
                    if self.poses and values[0]<=self.poses[-1][0]:continue
                    self.poses.append(values)
                    if self.cloud_input!='raw_sensor':
                        if len(self.pending_poses)>=100:self.sync_fault=True;continue
                        self.pending_poses.append(values)
                except ValueError:continue

    def tick(self):
        self.read_poses()
        if self.sync_fault:
            self.valid_pub.publish(Bool(data=False));self.status('SYNC_ERROR','Lost stream ordering or time reset; restart with a fresh trajectory');return
        # Both streams originate once per LIO update, in order. Reliable cloud
        # subscription is established BEFORE frontend starts. Overflow is fatal.
        while self.pending_clouds and (len(self.poses)>=2 if self.cloud_input=='raw_sensor' else self.pending_poses):
            m=self.pending_clouds[0]
            if self.cloud_input=='raw_sensor':
                stamp=self.stamp(m);poses=np.array(self.poses)
                if stamp<poses[0,0]:self.pending_clouds.popleft();continue
                if stamp>poses[-1,0]:break
                j=int(np.searchsorted(poses[:,0],stamp))
                if j==0:j=1
                if poses[j,0]-poses[j-1,0]>.2:self.pending_clouds.popleft();continue
                q=Slerp(poses[j-1:j+1,0],Rotation.from_quat(poses[j-1:j+1,4:8]))([stamp]).as_quat()[0]
                pose=np.concatenate(([stamp],[np.interp(stamp,poses[:,0],poses[:,k]) for k in range(1,4)],q))
            else:
                pose=self.pending_poses.popleft();stamp=float(pose[0])
            self.pending_clouds.popleft();self.paired_count+=1
            xyz=np.array(point_cloud2.read_points(m,field_names=('x','y','z'),skip_nans=True).tolist(),dtype=np.float32).reshape(-1,3)
            R=Rotation.from_quat(pose[4:8])
            if self.cloud_input=='raw_sensor':
                # Gazebo scan is instantaneous in the co-located LiDAR/IMU frame.
                body=xyz;world=R.apply(body)+pose[1:4]
                h=Header();h.frame_id=self.expected_cloud_frame;h.stamp=m.header.stamp
                world_message=point_cloud2.create_cloud_xyz32(h,world.tolist())
            else:
                body=(xyz-pose[1:4])@R.as_matrix();world_message=m
            self.clouds.append((stamp,world_message))
            header=Header();header.frame_id='ibtc_imu';header.stamp.sec=int(stamp);header.stamp.nanosec=int(round((stamp-int(stamp))*1e9))
            if header.stamp.nanosec==1000000000:header.stamp.sec+=1;header.stamp.nanosec=0
            fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z','intensity'))]
            self.body_pub.publish(point_cloud2.create_cloud(header,fields,np.column_stack((body,np.zeros(len(body)))).tolist()))
            odom=Odometry();odom.header=header;odom.header.frame_id=self.expected_cloud_frame;odom.child_frame_id='ibtc_imu'
            odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=map(float,pose[1:4])
            odom.pose.pose.orientation.x,odom.pose.pose.orientation.y,odom.pose.pose.orientation.z,odom.pose.pose.orientation.w=map(float,pose[4:8]);self.odom_pub.publish(odom)
        self.poll_handoff()
        if self.matcher.poll() is not None:
            self.valid_pub.publish(Bool(data=False));self.status('ERROR','Matcher exited',log=str(self.work/'matcher.log'));return
        while self.done:
            seq,result,pose,stamp,err=self.done.popleft()
            self.busy=False
            if seq!=self.sequence:continue
            if err:self.status('ERROR',err);self.last_verified=0.;continue
            age=self.last_image-stamp if self.last_image is not None else float('inf')
            accepted=result['accepted']=='1' and 0<=age<=self.max_age
            t=np.array([float(result[k]) for k in ('tx','ty','tz')]);q=Rotation.from_quat([float(result[k]) for k in ('qx','qy','qz','qw')])
            support=int(sum(np.linalg.norm(t-h[1])<.5 and (q.inv()*h[2]).magnitude()<np.deg2rad(5) for h in self.history if 0<stamp-h[0]<=self.window*8))
            verified=accepted and support>=2
            self.history.append((stamp,t,q) if accepted else (stamp,np.full(3,np.inf),Rotation.identity()))
            if accepted:
                transform=TransformStamped();transform.header.frame_id=self.map_frame;transform.child_frame_id=self.expected_cloud_frame
                transform.header.stamp.sec=int(stamp);transform.header.stamp.nanosec=int((stamp-int(stamp))*1e9)
                transform.transform.translation.x,transform.transform.translation.y,transform.transform.translation.z=map(float,t)
                quat=q.as_quat();transform.transform.rotation.x,transform.transform.rotation.y,transform.transform.rotation.z,transform.transform.rotation.w=map(float,quat)
                self.transform_pub.publish(transform)
                p=PoseStamped();p.header=transform.header;position=q.apply(pose[1:4])+t
                p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,position)
                quat=(q*Rotation.from_quat(pose[4:8])).as_quat()
                p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=map(float,quat)
                self.pose_pub.publish(p)
                if verified:self.verified_pub.publish(p)
                if verified and self.enable_handoff and self.handoff_state=='IDLE':self.start_handoff(t,q)
            self.last_verified=time.monotonic() if verified else 0.
            self.status('VERIFIED' if verified else 'VERIFYING' if accepted else 'SEARCHING','Diagnostic result only; not tracking health',age_seconds=age,match=result,support=support)
        fresh=time.monotonic()-self.last_input<self.max_age
        self.valid_pub.publish(Bool(data=fresh and time.monotonic()-self.last_verified<self.max_age))
        if not fresh:self.history.clear();self.status('STALE','No recent image input');return
        if self.busy:return
        if len(self.poses)<2 or len(self.images)<2 or not self.clouds:return
        # Require current sensor-time poses, not leftover log data.
        end=min(self.images[-1][0],self.poses[-1][0],self.clouds[-1][0]);start=end-self.window
        if self.last_window_end is not None and start<self.last_window_end:return
        if abs(self.last_image-self.poses[-1][0])>.5:self.status('WAITING','Trajectory is not synchronized with current raw images');return
        images=[x for x in self.images if start<=x[0]<=end]
        poses=np.array(self.poses);poses=poses[(poses[:,0]>=start-.3)&(poses[:,0]<=end+.3)]
        clouds=[m for stamp,m in self.clouds if start<stamp<=end]
        if len(images)<2 or len(poses)<2 or not clouds:return
        self.images=collections.deque((x for x in self.images if x[0]>end),maxlen=100)
        self.clouds=collections.deque((x for x in self.clouds if x[0]>end),maxlen=60)
        self.last_window_end=end;self.busy=True;self.sequence+=1;seq=self.sequence;self.last_launch=time.monotonic()
        self.status('MATCHING','Sensor-time window',start=start,end=end,images=len(images),clouds=len(clouds),paired_count=self.paired_count)
        self.worker=threading.Thread(target=self.process,args=(seq,images,poses,clouds,end),daemon=True);self.worker.start()

    def process(self,seq,images,poses,clouds,end):
        directory=self.work/f'query_{seq}';directory.mkdir()
        try:
            parts=[]
            for m in clouds:
                arr=np.array(point_cloud2.read_points(m,field_names=('x','y','z'),skip_nans=True).tolist(),dtype=np.float32).reshape(-1,3)
                parts.append(arr)
            pts=np.concatenate(parts);_,idx=np.unique(np.floor(pts/.15).astype(np.int32),axis=0,return_index=True);pts=pts[idx]
            cloud=directory/'cloud.pcd'
            with cloud.open('wb') as f:
                f.write(f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'.encode())
                f.write(np.column_stack((pts,np.zeros(len(pts)))).astype('<f4').tobytes())
            rotations=Slerp(poses[:,0],Rotation.from_quat(poses[:,4:8]));entries=[]
            Rci=self.Rci;tci=self.tci
            for i,(stamp,m) in enumerate([] if self.geometry_only else images):
                j=np.searchsorted(poses[:,0],stamp)
                if j==0 or j==len(poses) or poses[j,0]-poses[j-1,0]>.2:continue
                f=(stamp-poses[j-1,0])/(poses[j,0]-poses[j-1,0]);p=poses[j-1,1:4]*(1-f)+poses[j,1:4]*f
                pc=(pts-p)@rotations([stamp]).as_matrix()[0]@Rci.T+tci
                keep=pc[:,2]>.3;world=pts[keep];pc=pc[keep];uv=pc[:,:2]/pc[:,2:3]*320+[320.5,180.5]
                keep=(uv[:,0]>=30)&(uv[:,0]<610)&(uv[:,1]>=30)&(uv[:,1]<330)
                world=world[keep];uv=uv[keep];z=pc[keep,2]
                if len(uv)<10:continue
                order=np.argsort(z);_,unique=np.unique(np.rint(uv[order]).astype(int),axis=0,return_index=True);ids=order[unique];uv=uv[ids];world=world[ids]
                if m.width!=640 or m.height!=360 or m.encoding not in ('rgb8','bgr8'):raise ValueError('Only calibrated iris 640x360 RGB camera is supported')
                im=np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
                gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY if m.encoding=='rgb8' else cv2.COLOR_BGR2GRAY)
                corners=cv2.goodFeaturesToTrack(gray,300,.01,10,useHarrisDetector=True)
                if corners is None:continue
                corners=corners[:,0];distance,near=cKDTree(uv).query(corners);valid=distance<=2
                png=directory/f'{i}.png';txt=directory/f'{i}.txt';cv2.imwrite(str(png),gray)
                np.savetxt(txt,np.column_stack((corners[valid],world[near[valid]])))
                entries.append(f'{png} {txt} {stamp}\n')
            if not entries and not self.geometry_only:raise ValueError('No synchronized image/depth features')
            (directory/'frames.txt').write_text(f'{cloud} {len(entries)}\n'+''.join(entries))
            before=len(list(csv.DictReader(self.results.open()))) if self.results.exists() else 0
            self.matcher.stdin.write(f'{cloud} {len(entries)}\n'+''.join(entries));self.matcher.stdin.flush()
            deadline=time.monotonic()+120
            while not self.closed and time.monotonic()<deadline:
                if self.matcher.poll() is not None:raise RuntimeError('Matcher exited')
                if self.results.exists():
                    content=self.results.read_text();rows=list(csv.DictReader(io.StringIO(content)))
                    if content.endswith('\n') and len(rows)>before:
                        (directory/'result.json').write_text(json.dumps(rows[-1],indent=2))
                        pose=np.concatenate(([end],[np.interp(end,poses[:,0],poses[:,k]) for k in range(1,4)],rotations([end]).as_quat()[0]))
                        self.done.append((seq,rows[-1],pose,end,None));return
                time.sleep(.1)
            self.matcher.terminate()
            raise RuntimeError('Matcher timed out; restart node before retry')
        except Exception as e:
            self.done.append((seq,None,None,end,str(e)))
        finally:
            saved=sorted(self.work.glob('query_*'),key=lambda p:p.stat().st_mtime)
            for old in saved[:max(0,len(saved)-self.retain_queries)]:shutil.rmtree(old,ignore_errors=True)

    def start_handoff(self,t,q):
        if not self.seed_client.service_is_ready():return
        # Seed the CURRENT body pose, not the body pose at query acquisition.
        pose=self.poses[-1];position=q.apply(pose[1:4])+t
        rotation=q*Rotation.from_quat(pose[4:8])
        yaw,roll,pitch=rotation.as_euler('ZXY')  # service uses Rz * Rx * Ry
        request=Relocalize.Request();request.pcd_path=str(self.local_map)
        request.x,request.y,request.z=map(float,position)
        request.yaw,request.roll,request.pitch=map(float,(yaw,roll,pitch))
        self.handoff_future=self.seed_client.call_async(request)
        self.handoff_state='SEED_SENT';self.handoff_deadline=time.monotonic()+20

    def poll_handoff(self):
        if not self.enable_handoff:return
        if self.handoff_state in ('SEED_SENT','CHECKING'):
            if time.monotonic()>self.handoff_deadline:
                self.handoff_state='FAILED';self.handoff_future=None
            elif self.handoff_future and self.handoff_future.done():
                try:
                    response=self.handoff_future.result()
                    if self.handoff_state=='SEED_SENT':
                        self.handoff_state='CHECKING' if response.success else 'FAILED'
                    elif response.valid:self.handoff_state='INITIALIZED'
                    self.handoff_future=None
                except Exception:self.handoff_state='FAILED';self.handoff_future=None
            if self.handoff_state=='CHECKING' and self.handoff_future is None and self.check_client.service_is_ready():
                request=IsValid.Request();request.code=0
                self.handoff_future=self.check_client.call_async(request)
        self.handoff_pub.publish(String(data=json.dumps({'state':self.handoff_state,'note':'INITIALIZED means localizer initial alignment succeeded; its validity service is not a live tracking-health flag'})))

    def close(self):
        self.closed=True
        self.matcher.terminate()
        try:self.matcher.wait(timeout=5)
        except subprocess.TimeoutExpired:self.matcher.kill();self.matcher.wait()
        if self.worker:self.worker.join(timeout=3)
        self.log.close()


def main():
    rclpy.init();node=None
    try:
        node=Online();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
