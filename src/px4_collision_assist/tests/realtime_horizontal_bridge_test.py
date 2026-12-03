"""Real node test: live-only inputs, expiry, gravity gates and PX4 POSCTL output."""
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

# Some deployments restrict UDP ports for otherwise-valid ROS domains. The
# test's inputs and mock PX4 outputs remain isolated by names in either case.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('REALTIME_TEST_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '223'))

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from px4_msgs.msg import ObstacleDistance, VehicleStatus


def main():
    rclpy.init()
    node = rclpy.create_node('realtime_horizontal_regression')
    sensor = qos_profile_sensor_data
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cloud = node.create_publisher(PointCloud2, '/test/body_cloud', 10)
    odom = node.create_publisher(Odometry, '/test/odom', 10)
    gravity = node.create_publisher(Vector3Stamped, '/test/gravity', latched)
    tracking = node.create_publisher(String, '/test/tracking', latched)
    vehicle = node.create_publisher(VehicleStatus, '/test_vehicle/fmu/out/vehicle_status_v1', sensor)
    states, candidates, outputs = [], [], []
    subs = [node.create_subscription(String, '/realtime_cp_regression/status', lambda m: states.append(json.loads(m.data)), latched),
            node.create_subscription(ObstacleDistance, '/realtime_cp_regression/candidate', candidates.append, sensor),
            node.create_subscription(ObstacleDistance, '/test_vehicle/fmu/in/obstacle_distance', outputs.append, sensor)]
    exe = Path(get_package_prefix('px4_collision_assist'))/'lib/px4_collision_assist/local_obstacle_mapper'
    parameters = ['map_source:=realtime', 'base_to_sensor:=[0.0,0.0,0.0,0.0,0.0,0.0]',
                  'self_filter_half_size_m:=[0.1,0.1,0.1]', 'inflation_radius_m:=0.1',
                  'registered_cloud_topic:=/test/body_cloud', 'lio_odom_topic:=/test/odom',
                  'gravity_topic:=/test/gravity', 'tracking_topic:=/test/tracking',
                  'px4_namespace:=test_vehicle', 'use_sim_time:=false']
    processes = []

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.01)

    def sample(points=((.8, 0., 0.), (0., -.9, 0.)), *, with_gravity=True, age=0., frame='body'):
        ns = node.get_clock().now().nanoseconds-int(age*1e9)
        stamp = node.get_clock().now().to_msg()
        stamp.sec, stamp.nanosec = divmod(ns, 10**9)
        c = PointCloud2(); c.header.frame_id = frame; c.header.stamp = stamp
        c.height = 1; c.width = len(points); c.point_step = 12; c.row_step = c.width*12
        c.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1) for i, k in enumerate(('x','y','z'))]
        c.data = b''.join(struct.pack('<fff', *p) for p in points)
        o = Odometry(); o.header.stamp = stamp; o.header.frame_id = 'camera_init'; o.child_frame_id = 'body'; o.pose.pose.orientation.w = 1.
        g = Vector3Stamped(); g.header.stamp = stamp; g.header.frame_id = 'camera_init'; g.vector.z = -9.81
        cloud.publish(c)  # Intentionally before its matching pose.
        odom.publish(o)
        if with_gravity:
            gravity.publish(g)
        tracking.publish(String(data='TRACKING_OK'))
        s = VehicleStatus(); s.timestamp = int(time.monotonic()*1e6); s.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL; vehicle.publish(s)

    def stream(seconds, **kwargs):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            sample(**kwargs)
            spin(.05)

    with tempfile.TemporaryDirectory(prefix='realtime_horizontal_test_') as directory:
        def start(live):
            log = open(Path(directory)/f'node_{live}.log', 'w')
            args = [str(exe), '--ros-args', '-r', '__node:=realtime_cp_regression']
            for parameter in parameters+[f'publish_to_px4:={str(live).lower()}']:
                args += ['-p', parameter]
            child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append((child,log))
            end = time.monotonic()+10
            while time.monotonic()<end:
                assert child.poll() is None, Path(log.name).read_text()
                sample(); spin(.1)
                if states and states[-1].get('ready'):
                    return child
            raise AssertionError('No READY status: '+Path(log.name).read_text()+' '+str(states[-3:]))

        def stop(child):
            child.send_signal(signal.SIGINT)
            child.wait(timeout=5)
            spin(.2)

        try:
            child = start(False)
            assert candidates and 79<=candidates[-1].distances[0]<=80
            assert 89<=candidates[-1].distances[18]<=90
            assert candidates[-1].distances[36]==65535
            assert node.count_publishers('/test_vehicle/fmu/in/obstacle_distance')==0
            pubs, inputs = node.get_publisher_names_and_types_by_node('realtime_cp_regression','/'), node.get_subscriber_names_and_types_by_node('realtime_cp_regression','/')
            assert not any(t in ('/Laser_map','/mid360s/obstacle_ray_cloud','/mid360s/obstacle_ray_cloud_rotor_filtered') for t,_ in inputs)
            assert not any('vehicle_command' in t or t=='/tf' for t,_ in pubs)
            stream(.45, points=((0., -.9, 0.),))
            assert candidates[-1].distances[0]==65535, 'Expired front obstacle persisted'
            stream(.45, with_gravity=False)
            assert not states[-1]['ready'] and 'GRAVITY' in states[-1]['reason']
            assert all(v==65535 for v in candidates[-1].distances)
            stream(.35); assert states[-1]['ready']
            stream(.2, frame='camera_init')
            assert all(v==65535 for v in candidates[-1].distances)
            stream(.35); stream(.2, age=1.)
            assert all(v==65535 for v in candidates[-1].distances)
            stream(.35); stream(.2, points=())
            assert all(v==65535 for v in candidates[-1].distances)
            stop(child); states.clear(); candidates.clear(); outputs.clear()
            child = start(True); stream(.25)
            assert outputs and 79<=outputs[-1].distances[0]<=80
            # Entire message is backdated to its oldest retained scan START.
            assert outputs[-1].timestamp < int(time.monotonic()*1e6)-90000
            stream(.4, with_gravity=False); before=len(outputs); stream(.2, with_gravity=False)
            assert len(outputs)==before, 'Stale input still reached PX4'
            stop(child)
            print('PASS live-only graph, asynchronous pose pairing, FRD sectors, TTL, missing gravity, invalid/empty/stale scans, dry-run and live timestamp/staleness gates')
        finally:
            for child, log in processes:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try: child.wait(timeout=3)
                    except subprocess.TimeoutExpired: child.kill(); child.wait()
                log.close()
            node.destroy_node(); rclpy.shutdown()


if __name__=='__main__':
    main()
