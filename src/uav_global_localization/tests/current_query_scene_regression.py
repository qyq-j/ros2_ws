#!/usr/bin/env python3
"""Disjoint captured BTC queries -> real candidate -> real scene ICP/routes. No flight owner."""
import argparse
import array
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.context import Context
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import Odometry,Path as PathMessage
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from px4_msgs.msg import VehicleLocalPosition,VehicleStatus,VehicleCommand
sys.path.insert(0,str(Path(__file__).parents[1]/'tools'))
from survey_views import mounting
from ground_scene_regression import set_pose
from live_candidate_regression import read_xyz

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--request',type=Path,required=True)
    parser.add_argument('--scene-directory',type=Path,required=True)
    parser.add_argument('--btc-driver',type=Path,required=True)
    parser.add_argument('--scene-binary',type=Path,required=True)
    parser.add_argument('--output-directory',type=Path,required=True)
    parser.add_argument('--btc-config',type=Path)
    args=parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID')=='222' and os.environ.get('ROS_LOCALHOST_ONLY')=='0'
    out=args.output_directory.resolve();out.mkdir(parents=True,exist_ok=True)
    request=json.loads(args.request.read_text());metadata=json.loads((args.scene_directory/'scene.json').read_text())
    # Local acquisition poses are input data. The initial global map relation
    # must come from BTC, never from the separate diagnostic ICP experiment.
    request.pop('initial_offset',None);request.pop('map',None);request.pop('map_prepared',None)
    times=[];digests=[]
    for item in request['queries']:
        cloud_file=Path(item['file']);capture=json.loads((cloud_file.parent/'capture.json').read_text())
        times.append(capture['query_publish_stamp_ns']);digests.append(hashlib.sha256(cloud_file.read_bytes()).hexdigest())
    assert len(times)==3 and len(set(digests))==3 and all(b-a>1000000000 for a,b in zip(times,times[1:]))
    scene=out/'scene_fixture';(scene/'versions').mkdir(parents=True,exist_ok=True)
    for name in ['scene.json','mission.json']:shutil.copyfile(args.scene_directory/name,scene/name)
    target=scene/metadata['map_file']
    if not target.exists():os.link(args.scene_directory/metadata['map_file'],target)
    package=Path(__file__).parents[1];config=args.btc_config or package/'config/btc_sim.yaml'
    mount=mounting(json.loads((package.parent/'px4_slam_cpp/config/vehicle_mounts.json').read_text())['MB-01A']['base_to_fastlio_body'])
    body=np.array(request['queries'][0]['local_pose'])@np.linalg.inv(mount)
    log=(out/'scene.log').open('w')
    scene_command=['taskset','-c','24,25',str(args.scene_binary.resolve()),'--ros-args',
        '-p','scene_directory:='+str(scene),'-p','mode:=inspection','-p','localization_backend:=btc_seeded',
        '-p','px4_namespace:=recorded_fixture','-p','require_global_routes:=true']
    scene_process=None
    driver=None;driver_log=None
    rclpy.init();node=Node('isolated_current_query_scene_fixture')
    monitor_context=Context();rclpy.init(context=monitor_context)
    monitor=Node('isolated_current_query_monitor',context=monitor_context)
    latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    contexts=[];states=[];candidates=[];routes=[];commands=[]
    subs=[monitor.create_subscription(String,'/inspection_scene/localization_context',lambda m:contexts.append(json.loads(m.data)),latched),
        monitor.create_subscription(String,'/inspection_scene/status',lambda m:states.append(json.loads(m.data)),latched),
        monitor.create_subscription(String,'/inspection_scene/global_candidate',lambda m:candidates.append(json.loads(m.data)),10),
        monitor.create_subscription(PathMessage,'/global_path',lambda m:routes.append(len(m.poses)),latched),
        monitor.create_subscription(VehicleCommand,'/recorded_fixture/fmu/in/vehicle_command',lambda m:commands.append(m),10)]
    odom_pub=node.create_publisher(Odometry,'/ego/odom',qos_profile_sensor_data)
    position_pub=node.create_publisher(VehicleLocalPosition,'/recorded_fixture/fmu/out/vehicle_local_position_v1',qos_profile_sensor_data)
    vehicle_pub=node.create_publisher(VehicleStatus,'/recorded_fixture/fmu/out/vehicle_status_v1',qos_profile_sensor_data)
    cloud_pub=node.create_publisher(PointCloud2,'/merged_pointcloud',qos_profile_sensor_data)
    started=time.monotonic();next_telemetry=0;sent=0;cloud_receipts=[]
    try:
        scene_process=subprocess.Popen(scene_command,stdout=log,stderr=subprocess.STDOUT)
        while time.monotonic()-started<220:
            assert scene_process.poll() is None,'Scene process exited; inspect scene.log'
            wall=time.monotonic()
            if wall>=next_telemetry:
                now=node.get_clock().now();odometry=Odometry();odometry.header.frame_id='ego_map';odometry.header.stamp=now.to_msg();set_pose(odometry.pose.pose,body);odom_pub.publish(odometry)
                status=VehicleStatus();status.arming_state=status.ARMING_STATE_DISARMED;vehicle_pub.publish(status)
                position=VehicleLocalPosition();position.xy_valid=position.z_valid=position.v_xy_valid=position.v_z_valid=True
                position.x,position.y,position.z=float(body[1,3]),float(body[0,3]),float(-body[2,3]);position_pub.publish(position)
                next_telemetry=wall+.025
            if driver is None and contexts and contexts[-1]['eligible']:
                request.update(context=contexts[-1],map_dir=str((args.scene_directory/'localization/btc'/metadata['map_id']).resolve()),
                    output_directory=str(out/'btc'),confirmation_tracking=True)
                path=out/'request.json';path.write_text(json.dumps(request,indent=2)+'\n')
                driver_log=(out/'btc.log').open('w');driver=subprocess.Popen(['taskset','-c','26,27',str(args.btc_driver.resolve()),str(config.resolve()),'--sequence',str(path)],stdout=driver_log,stderr=subprocess.STDOUT)
            if candidates and sent<3 and (sent==0 or (states and states[-1]['confirmations']>=sent)):
                # Each original aggregate is submitted ONCE, after the prior
                # source was confirmed. Never retimestamp one cached scan to
                # manufacture independent confirmations.
                item=request['queries'][sent];pose=np.array(item['local_pose']);xyz=read_xyz(Path(item['file']));xyz=xyz@pose[:3,:3].T+pose[:3,3]
                cloud=PointCloud2();cloud.header.frame_id='ego_map';cloud.header.stamp=node.get_clock().now().to_msg()
                cloud.height=1;cloud.width=len(xyz);cloud.point_step=12;cloud.row_step=12*len(xyz);cloud.is_dense=True
                cloud.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(['x','y','z'])]
                cloud.data=array.array('B',xyz.astype('<f4').tobytes());cloud_pub.publish(cloud);cloud_receipts.append(wall-started);sent+=1
            rclpy.spin_once(monitor,timeout_sec=.005);rclpy.spin_once(node,timeout_sec=0)
            if states and states[-1]['ready'] and routes:break
            if driver is not None and driver.poll() not in (None,0):raise RuntimeError('BTC sequence rejected; inspect btc.log')
        result={'candidate':candidates[-1] if candidates else None,'scene_status':states[-1] if states else None,
            'global_path_points':routes[-1] if routes else 0,'independent_scene_clouds_sent':sent,'cloud_receipts':cloud_receipts,
            'flight_commands':len(commands),'elapsed_s':time.monotonic()-started,
            'original_query_publish_stamps_ns':times,'original_query_sha256':digests,
            'scope':'Disjoint real captured query aggregates retimed for isolated matching/receiver verification; no physical or Gazebo flight.'}
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
        assert candidates and candidates[-1]['confirmations']>=3
        assert states and states[-1]['ready'] and states[-1]['global_route_legs']==9 and routes
        assert sent==3 and not commands
    finally:
        monitor.destroy_node();monitor_context.shutdown();node.destroy_node();rclpy.shutdown()
        for p in [scene_process,driver]:
            if p and p.poll() is None:p.send_signal(signal.SIGINT)
        for p in [scene_process,driver]:
            if p:
                try:p.wait(timeout=12)
                except subprocess.TimeoutExpired:p.kill();p.wait()
        log.close()
        if driver_log:driver_log.close()
if __name__=='__main__':main()
