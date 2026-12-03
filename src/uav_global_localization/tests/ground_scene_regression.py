#!/usr/bin/env python3
"""Held-out real pre-arm scans -> BTC -> actual scene ICP/routes, isolated/no tracker."""
import argparse
import array
import collections
import copy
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
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as PathMessage
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, VehicleCommand
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
sys.path.insert(0, str(Path(__file__).parents[1]/'tools'))
from survey_views import messages, interpolate, mounting, points, rotation


def quaternion(matrix):
    # This fixture needs arbitrary rotations, including sensor pitch.
    r = matrix[:3, :3]
    values, vectors = np.linalg.eigh(np.array([
        [r[0,0]-r[1,1]-r[2,2], r[1,0]+r[0,1], r[2,0]+r[0,2], r[2,1]-r[1,2]],
        [r[1,0]+r[0,1], r[1,1]-r[0,0]-r[2,2], r[2,1]+r[1,2], r[0,2]-r[2,0]],
        [r[2,0]+r[0,2], r[2,1]+r[1,2], r[2,2]-r[0,0]-r[1,1], r[1,0]-r[0,1]],
        [r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], np.trace(r)]])/3.)
    q = vectors[:, np.argmax(values)]
    return q if q[3] >= 0 else -q


def set_pose(pose, matrix):
    pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quaternion(matrix))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene-directory', type=Path, required=True)
    parser.add_argument('--btc-binary', type=Path, required=True)
    parser.add_argument('--scene-binary', type=Path, required=True)
    parser.add_argument('--output-directory', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=140.)
    parser.add_argument('--rate', type=float, default=.18)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '222' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=0')
    out = args.output_directory.resolve();out.mkdir(parents=True, exist_ok=True)
    metadata = json.loads((args.scene_directory/'scene.json').read_text())
    cache = args.scene_directory/'localization/btc'/metadata['map_id']
    manifest = json.loads((cache/'manifest.json').read_text())
    bank = json.loads((cache/manifest['views_manifest_file']).read_text())
    replay = Path(bank['source']['replay'])
    end_reference = max(v['source_stamp_ns'] for v in bank['views'])
    first = end_reference+1000000000
    stop = first+8000000000
    for storage, status in messages(replay, '/uav_1/fmu/out/vehicle_status_v1', first, stop, with_storage=True):
        if status.arming_state == status.ARMING_STATE_ARMED:
            stop = storage-400000000;break
    scans = [(m, points(m)) for m in messages(replay, '/rplidar_ros/out', first, stop)]
    if len(scans) < 40:
        raise RuntimeError('Insufficient disjoint held-out pre-arm scans')
    stamps = [m.header.stamp.sec*1000000000+m.header.stamp.nanosec for m, _ in scans]
    assert all(a < b for a, b in zip(stamps, stamps[1:])) and stamps[0] > end_reference
    sample_first = min(first, bank['views'][0]['source_stamp_ns'])-1000000000
    odom = []
    for message in messages(replay, '/ego/odom', sample_first, stop+1000000000):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        odom.append((message.header.stamp.sec*1000000000+message.header.stamp.nanosec,
                     [p.x,p.y,p.z], [q.x,q.y,q.z,q.w]))
    odom.sort(key=lambda v:v[0]);times = [v[0] for v in odom]
    mount = mounting(bank['source']['identity']['mount'])
    first_view = bank['views'][0]
    record_anchor = interpolate(odom, times, first_view['source_stamp_ns'])@mount
    scene_from_record = np.array(first_view['pose'])@np.linalg.inv(record_anchor)
    expected = np.eye(4);a=.2;expected[:3,:3]=[[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]];expected[:3,3]=[2.,-1.,.1]
    # Assign a new arbitrary local navigation frame. The runtime receives only
    # local acquisition TF, never expected or an initial global pose.
    local_from_record = np.linalg.inv(expected)@scene_from_record
    fixture = out/'scene_fixture';(fixture/'versions').mkdir(parents=True, exist_ok=True)
    for name in ['scene.json','mission.json']:
        shutil.copyfile(args.scene_directory/name, fixture/name)
    target = fixture/metadata['map_file']
    if not target.exists():os.link(args.scene_directory/metadata['map_file'], target)
    config = Path(__file__).parents[1]/'config/btc_sim.yaml'
    commands = [
        [str(args.scene_binary.resolve()), '--ros-args', '-p', 'scene_directory:='+str(fixture), '-p', 'mode:=inspection',
         '-p', 'localization_backend:=btc_seeded', '-p', 'px4_namespace:=uav_1', '-p', 'require_global_routes:=true', '-p', 'use_sim_time:=true'],
        [str(args.btc_binary.resolve()), '--ros-args', '-p', 'map_dir:='+str(cache.resolve()), '-p', 'btc_config:='+str(config.resolve()),
         '-p', 'use_sim_time:=true', '-p', 'tf_wait_timeout_s:=0.3', '-p', 'diagnostic_dir:='+str(out/'queries')]
    ]
    cpus=sorted(os.sched_getaffinity(0));affinity=','.join(map(str,cpus[-4:]))
    handles=[(out/'scene.log').open('w'),(out/'btc.log').open('w')]
    children=[subprocess.Popen(['taskset','-c',affinity,*command], stdout=log, stderr=subprocess.STDOUT) for command,log in zip(commands,handles)]
    rclpy.init();node=Node('heldout_ground_fixture')
    latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    states=[];contexts=[];candidates=[];global_poses=[];btc_ready=[];paths=[];flight_commands=[]
    subscriptions=[node.create_subscription(String,'/inspection_scene/localization_context',lambda m:contexts.append(json.loads(m.data)),latched),
        node.create_subscription(String,'/inspection_scene/status',lambda m:states.append(json.loads(m.data)),latched),
        node.create_subscription(String,'/inspection_scene/global_candidate',lambda m:candidates.append(json.loads(m.data)),10),
        node.create_subscription(PoseStamped,'/global_pose',lambda m:global_poses.append(m),10),
        node.create_subscription(String,'/global_localization/status',lambda m:btc_ready.append(m.data),latched),
        node.create_subscription(PathMessage,'/global_path',lambda m:paths.append(len(m.poses)),latched),
        node.create_subscription(VehicleCommand,'/uav_1/fmu/in/vehicle_command',lambda m:flight_commands.append(m),10)]
    clock_pub=node.create_publisher(Clock,'/clock',10)
    local_pub=node.create_publisher(VehicleLocalPosition,'/uav_1/fmu/out/vehicle_local_position_v1',qos_profile_sensor_data)
    status_pub=node.create_publisher(VehicleStatus,'/uav_1/fmu/out/vehicle_status_v1',qos_profile_sensor_data)
    odom_pub=node.create_publisher(Odometry,'/ego/odom',qos_profile_sensor_data)
    raw_pub=node.create_publisher(PointCloud2,'/rplidar_ros/out',qos_profile_sensor_data)
    merged_pub=node.create_publisher(PointCloud2,'/merged_pointcloud',qos_profile_sensor_data)
    broadcaster=TransformBroadcaster(node);delayed=collections.deque()
    started=time.monotonic();playing=None;index=0;next_telemetry=0.;last_tf=0
    try:
        while time.monotonic()-started < args.timeout:
            for child in children:assert child.poll() is None, 'Child exited; inspect scene.log/btc.log'
            wall=time.monotonic()
            if playing is None and any(s.startswith('READY:') for s in btc_ready) and contexts and contexts[-1]['eligible']:playing=wall
            ns=stamps[0] if playing is None else min(stamps[-1]+20000000,stamps[0]+int((wall-playing)*args.rate*1e9))
            record_sensor=interpolate(odom,times,ns)@mount;local_sensor=local_from_record@record_sensor;body=local_sensor@np.linalg.inv(mount)
            if wall>=next_telemetry:
                clock=Clock();clock.clock.sec=ns//1000000000;clock.clock.nanosec=ns%1000000000;clock_pub.publish(clock)
                status=VehicleStatus();status.timestamp=ns//1000;status.arming_state=status.ARMING_STATE_DISARMED;status.nav_state=status.NAVIGATION_STATE_POSCTL;status_pub.publish(status)
                position=VehicleLocalPosition();position.timestamp=ns//1000;position.xy_valid=position.z_valid=position.v_xy_valid=position.v_z_valid=True
                position.x,position.y,position.z=float(body[1,3]),float(body[0,3]),float(-body[2,3]);local_pub.publish(position)
                message=Odometry();message.header.frame_id='ego_map';message.header.stamp=clock.clock;message.child_frame_id='base_link';set_pose(message.pose.pose,body);odom_pub.publish(message)
                if ns>last_tf:
                    t=TransformStamped();t.header.frame_id='ego_map';t.child_frame_id='heldout_sensor';t.header.stamp=clock.clock
                    t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,local_sensor[:3,3]);q=quaternion(local_sensor)
                    t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,q)
                    delayed.append((wall+.1,t));last_tf=ns
                next_telemetry=wall+.03
            while delayed and delayed[0][0]<=wall:broadcaster.sendTransform(delayed.popleft()[1])
            if playing is not None and index<len(scans) and stamps[index]<=ns:
                raw,xyz=scans[index];raw=copy.deepcopy(raw);raw.header.frame_id='heldout_sensor';raw_pub.publish(raw)
                pose=local_from_record@(interpolate(odom,times,stamps[index])@mount)
                transformed=xyz@pose[:3,:3].T+pose[:3,3]
                cloud=PointCloud2();cloud.header.stamp=raw.header.stamp;cloud.header.frame_id='ego_map';cloud.height=1;cloud.width=len(transformed);cloud.point_step=12;cloud.row_step=12*len(transformed);cloud.is_dense=True
                cloud.fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(['x','y','z'])]
                cloud.data=array.array('B',transformed.astype('<f4').tobytes());merged_pub.publish(cloud);index+=1
            rclpy.spin_once(node,timeout_sec=.005)
            if candidates and global_poses and states and states[-1]['ready'] and paths:break
        result={'candidate':candidates[-1] if candidates else None,'scene_status':states[-1] if states else None,
                'global_path_points':paths[-1] if paths else 0,'scans_sent':index,'heldout_first_ns':stamps[0],
                'heldout_last_ns':stamps[-1],'last_training_stamp_ns':end_reference,'tf_wall_delay_s':.1,
                'elapsed_s':time.monotonic()-started,'flight_commands':len(flight_commands),
                'scope':'Disjoint temporal windows from one real survey; no independent-day or physical-flight accuracy claim.'}
        if candidates and global_poses:
            actual=np.array(candidates[-1]['scene_from_ego']);pose=global_poses[-1]
            source_stamp=pose.header.stamp.sec*1000000000+pose.header.stamp.nanosec
            assert source_stamp==candidates[-1]['source_stamp_ns']
            local_pose=local_from_record@(interpolate(odom,times,source_stamp)@mount)
            predicted=actual@local_pose
            q=pose.pose.orientation;actual_sensor=np.eye(4);actual_sensor[:3,:3]=rotation([q.x,q.y,q.z,q.w])
            actual_sensor[:3,3]=[pose.pose.position.x,pose.pose.position.y,pose.pose.position.z]
            result['candidate_pose_translation_consistency_m']=float(np.linalg.norm(predicted[:3,3]-actual_sensor[:3,3]))
            relative=predicted[:3,:3].T@actual_sensor[:3,:3]
            result['candidate_pose_rotation_consistency_rad']=float(np.arccos(np.clip((np.trace(relative)-1)/2,-1.,1.)))
            assert result['candidate_pose_translation_consistency_m']<.005
            assert result['candidate_pose_rotation_consistency_rad']<.005
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
        assert candidates and candidates[-1]['confirmations']>=3,'No three-window BTC candidate'
        assert states and states[-1]['ready'] and states[-1]['global_route_ready'],'Scene did not pass actual ICP and route preparation'
        assert states[-1]['global_route_legs']==9 and paths[-1]>0 and not flight_commands
    finally:
        node.destroy_node();rclpy.shutdown()
        for child in children:
            if child.poll() is None:child.send_signal(signal.SIGINT)
        for child in children:
            try:child.wait(timeout=12)
            except subprocess.TimeoutExpired:child.kill();child.wait()
        for handle in handles:handle.close()


if __name__=='__main__':main()
