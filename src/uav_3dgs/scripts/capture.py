#!/usr/bin/env python3
"""Capture matched raw image + post-VIO body pose/cloud, without SLAM changes."""
import json,math,time,signal
from collections import OrderedDict
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import Image,PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from cv_bridge import CvBridge
from scipy.spatial.transform import Rotation
from gs_geometry import stamp_ns,pose_matrix,camera_from_world,cloud_xyz,projected_colored_points,atomic_json


class Capture(Node):
    def __init__(self):
        super().__init__('gs_capture')
        def param(k,v):return self.declare_parameter(k,v).value
        session=param('session_dir','').strip()
        if not session:raise ValueError('session_dir is required')
        self.root=Path(session).expanduser().resolve()
        self.root.mkdir(parents=True,exist_ok=False) # Never overwrite or append another session.
        for name in ['images','frames']:(self.root/name).mkdir()
        self.K=np.eye(3);self.width=int(param('width',640));self.height=int(param('height',360))
        intr=param('intrinsics',[320.,320.,320.5,180.5]);self.dist=np.array(param('distortion',[0.,0.,0.,0.]))
        self.K[0,0],self.K[1,1],self.K[0,2],self.K[1,2]=intr
        self.Rci=np.array(param('R_camera_body',np.eye(3).ravel().tolist())).reshape(3,3)
        self.tci=np.array(param('t_camera_body',[0.,0.,0.]))
        self.world=param('world_frame','camera_init');self.body=param('body_frame','fastlivo_body')
        self.image_topic=param('image_topic','/sim_camera/rgb/image_raw');self.odom_topic=param('odom_topic','/btc/odom');self.cloud_topic=param('cloud_topic','/btc/body_cloud')
        self.offset=float(param('image_time_offset',0.));self.interval=float(param('image_interval',.5))
        self.limit=int(param('max_frames',300));self.tolerance=int(float(param('sync_tolerance',.005))*1e9)
        if not 0<self.interval<=10 or not 2<=self.limit<=10000 or not 0<=self.tolerance<=10000000:raise ValueError('invalid capture bounds')
        self.params_expected={
            'common.img_en':1,'common.img_topic':self.image_topic,'publish.btc_inputs_en':True,'camera.scale':1.,
            'camera.cam_width':self.width,'camera.cam_height':self.height,
            'extrin_calib.Rcl':param('expected_Rcl',np.eye(3).ravel().tolist()),
            'extrin_calib.Pcl':param('expected_Pcl',[0.,0.,0.]),
            'extrin_calib.extrinsic_R':param('expected_Ril',np.eye(3).ravel().tolist()),
            'extrin_calib.extrinsic_T':param('expected_til',[0.,0.,0.])}
        for k,v in zip(['cam_fx','cam_fy','cam_cx','cam_cy'],intr):self.params_expected['camera.'+k]=v
        for k,v in zip(['cam_d0','cam_d1','cam_d2','cam_d3'],self.dist):self.params_expected['camera.'+k]=float(v)
        self.frontend=param('frontend_node','/laserMapping').rstrip('/')
        self.client=self.create_client(GetParameters,self.frontend+'/get_parameters');self.check=None;self.config_ok=False
        self.bridge=CvBridge();self.buffers={k:OrderedDict() for k in ['image','odom','cloud']}
        self.rows=[];self.last_pose=None;self.last_saved_ns=None;self.last_input={};self.receipts={};self.dropped=0;self.state='WAITING_FOR_FRONTEND';self.reason='waiting for frontend parameters';self.closed=False
        self.metadata={'format':'uav_3dgs_capture_v1','world_frame':self.world,'body_frame':self.body,'vehicle_model':param('vehicle_model','MB-01A'),
            'width':self.width,'height':self.height,'intrinsics':list(map(float,intr)),
            'distortion':self.dist.tolist(),'images_undistorted':True,
            'R_camera_body':self.Rci.tolist(),'t_camera_body':self.tci.tolist(),
            'image_topic':self.image_topic,'odom_topic':self.odom_topic,'cloud_topic':self.cloud_topic,
            'image_time_offset':self.offset,'config_source':param('config_source',''),
            'sync_tolerance_ns':self.tolerance,'created_wall_time':time.time(),
            'map_policy':'single continuous frontend session; no PGO/HBA/map correction applied'}
        self.journal=(self.root/'frames.jsonl').open('x',buffering=1)
        self.status_pub=self.create_publisher(String,'/gs/capture/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subs=[self.create_subscription(Image,self.image_topic,lambda m:self.receive('image',m),qos_profile_sensor_data),
                   self.create_subscription(Odometry,self.odom_topic,lambda m:self.receive('odom',m),qos_profile_sensor_data),
                   self.create_subscription(PointCloud2,self.cloud_topic,lambda m:self.receive('cloud',m),qos_profile_sensor_data)]
        self.service=self.create_service(Trigger,'/gs/capture/stop',self.stop)
        self.timer=self.create_timer(.5,self.tick)
        self.save_manifest();self.get_logger().info('New dataset: '+str(self.root)+'; waiting for validated FAST-LIVO2 inputs')

    def fault(self,reason):
        self.state='FAULT';self.reason=reason;self.closed=True
        for b in self.buffers.values():b.clear()
        self.save_manifest();self.get_logger().error(reason)

    def receive(self,kind,msg):
        if self.closed:return
        ns=stamp_ns(msg.header.stamp)+(round(self.offset*1e9) if kind=='image' else 0)
        if ns<=0:return
        if kind in self.last_input and ns<self.last_input[kind]:self.fault('timestamp went backwards; restart frontend/exporter in a NEW session');return
        self.last_input[kind]=ns;self.receipts[kind]=time.monotonic()
        if not self.config_ok:return
        self.buffers[kind][ns]=msg
        # Small finite buffers; do not retain all images/clouds in memory.
        while len(self.buffers[kind])>24:self.buffers[kind].popitem(last=False);self.dropped+=1
        self.match()

    def match(self):
        for ti,image in list(self.buffers['image'].items()):
            if self.last_saved_ns is not None and ti-self.last_saved_ns<self.interval*1e9:
                self.buffers['image'].pop(ti,None);continue
            if not self.buffers['odom'] or not self.buffers['cloud']:continue
            to=min(self.buffers['odom'],key=lambda t:abs(t-ti));tc=min(self.buffers['cloud'],key=lambda t:abs(t-to))
            # Body cloud + state must be exactly one frontend pair. Image tolerance is explicit.
            if tc!=to or abs(to-ti)>self.tolerance:
                if max(self.buffers['odom'])>ti+self.tolerance and max(self.buffers['cloud'])>ti+self.tolerance:
                    self.buffers['image'].pop(ti,None);self.dropped+=1
                continue
            odom=self.buffers['odom'][to];cloud=self.buffers['cloud'][tc]
            self.buffers['image'].pop(ti,None)
            for kind,cut in [('odom',to),('cloud',tc)]:
                for t in list(self.buffers[kind]):
                    if t<=cut:self.buffers[kind].pop(t,None)
            try:self.store(ti,to,image,odom,cloud)
            except Exception as e:self.fault(str(e));return
            if self.closed:return

    def store(self,ti,to,image,odom,cloud):
        if odom.header.frame_id!=self.world or odom.child_frame_id!=self.body or cloud.header.frame_id!=self.body:raise ValueError('unexpected odometry/cloud frame; no implicit frame conversion')
        pose=odom.pose.pose;p=pose.position;q=pose.orientation
        T=pose_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
        if self.last_pose is not None:
            dt=(to-self.last_saved_ns)*1e-9;distance=np.linalg.norm(T[:3,3]-self.last_pose[:3,3])
            angle=Rotation.from_matrix(self.last_pose[:3,:3].T@T[:3,:3]).magnitude()
            if distance>3.*max(dt,0)+.5:raise ValueError('odometry jump; keep this incomplete session separate')
            if distance<.12 and angle<math.radians(3):return # Static duplicates do not improve coverage.
        bgr=self.bridge.imgmsg_to_cv2(image,desired_encoding='bgr8')
        if bgr.shape[:2]!=(self.height,self.width):raise ValueError('image dimensions differ from calibrated camera; refusing silent resize')
        undist=cv2.undistort(bgr,self.K,self.dist,None,self.K)
        xyz=cloud_xyz(cloud)
        world,rgb=projected_colored_points(xyz,T,self.Rci,self.tci,self.K,undist,3000)
        if len(world)<50:self.dropped+=1;return
        idx=len(self.rows)+1;name=f'{idx:06d}.png'
        if not cv2.imwrite(str(self.root/'images'/name),undist):raise IOError('image write failed')
        Rcw,tcw=camera_from_world(T,self.Rci,self.tci)
        np.savez_compressed(self.root/'frames'/f'{idx:06d}.npz',body_xyz=xyz,world_xyz=world,rgb=rgb,T_world_body=T,R_camera_world=Rcw,t_camera_world=tcw)
        row={'id':idx,'image':name,'image_stamp_ns':ti,'original_image_stamp_ns':stamp_ns(image.header.stamp),
             'odom_stamp_ns':to,'image_pose_dt_ns':to-ti,'frame_file':f'frames/{idx:06d}.npz',
             'T_world_body':T.tolist(),'q_camera_world_wxyz':np.roll(Rotation.from_matrix(Rcw).as_quat(),1).tolist(),
             't_camera_world':tcw.tolist(),'seed_points':len(world)}
        self.journal.write(json.dumps(row)+'\n');self.journal.flush();self.rows.append(row)
        self.last_saved_ns=to;self.last_pose=T;self.state='CAPTURING';self.reason='paired raw images + post-VIO pose/cloud'
        if idx%10==0:self.get_logger().info(f'Saved {idx}/{self.limit} views; last pairing error={(to-ti)/1e6:.3f} ms');self.save_manifest()
        if idx>=self.limit:self.closed=True;self.state='STOPPED';self.reason='max_frames reached';self.save_manifest()

    def save_manifest(self):
        atomic_json(self.root/'capture.json',dict(self.metadata,state=self.state,reason=self.reason,frames=len(self.rows),dropped=self.dropped,frontend_verified=self.config_ok))

    def tick(self):
        if not self.config_ok and not self.closed:
            if self.check is None and self.client.service_is_ready():
                req=GetParameters.Request();req.names=list(self.params_expected)+['time_offset.img_time_offset','time_offset.exposure_time_init']
                self.check=self.client.call_async(req)
            if self.check is not None and self.check.done():
                try:
                    values=[parameter_value_to_python(x) for x in self.check.result().values]
                    if len(values)!=len(self.params_expected)+2:raise ValueError('incomplete frontend parameters')
                    for (k,expected),actual in zip(self.params_expected.items(),values):
                        same=actual==expected if isinstance(expected,str) else (actual is not None and np.asarray(actual).shape==np.asarray(expected).shape and np.allclose(actual,expected,atol=1e-7,rtol=0))
                        if not same:raise ValueError('frontend calibration/config mismatch: '+k)
                    if abs(float(values[-2])+float(values[-1])-self.offset)>1e-8:raise ValueError('frontend image time offset differs from capture')
                    self.config_ok=True;self.metadata['frontend_parameters']=dict(zip(list(self.params_expected)+['time_offset.img_time_offset','time_offset.exposure_time_init'],values))
                    self.state='WAITING_FOR_INPUT';self.reason='frontend calibration verified';self.save_manifest();self.get_logger().info('Calibration verified; collecting raw images with matching VIO poses')
                except Exception as e:self.fault('frontend verification failed: '+str(e))
        ages={k:round(time.monotonic()-v,2) for k,v in self.receipts.items()}
        state=self.state
        if self.config_ok and not self.closed and (len(ages)<3 or any(v>3 for v in ages.values())):state='WAITING_FOR_INPUT'
        self.status_pub.publish(String(data=json.dumps(dict(state=state,reason=self.reason,frames=len(self.rows),limit=self.limit,dropped=self.dropped,input_age_seconds=ages,session_dir=str(self.root),frontend_verified=self.config_ok))))

    def stop(self,request,response):
        self.closed=True
        if self.state!='FAULT':self.state='STOPPED';self.reason='operator stopped capture'
        for b in self.buffers.values():b.clear()
        self.save_manifest();response.success=self.state!='FAULT';response.message=str(self.root)+f'; saved {len(self.rows)} views; '+self.reason
        return response

    def finish(self):
        if self.state!='FAULT':self.state='STOPPED';self.reason='capture process exited'
        self.closed=True;self.save_manifest();self.journal.close()


def main():
    rclpy.init();node=None
    try:
        node=Capture();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        if node is not None:node.finish();node.destroy_node()
        rclpy.try_shutdown()
if __name__=='__main__':main()
