#!/usr/bin/env python3
"""Production CustomMsg -> PointCloud2 bridge in an isolated test ROS domain."""
from pathlib import Path
import signal
import struct
import subprocess
import time
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import PointCloud2

exe=Path(get_package_prefix('mid360s_gazebo'))/'lib/mid360s_gazebo/mid360s_cloud_bridge'
rclpy.init();node=rclpy.create_node('mid360s_conversion_fixture')
received=[]
publisher=node.create_publisher(CustomMsg,'/conversion_test/raw',qos_profile_sensor_data)
subscription=node.create_subscription(PointCloud2,'/conversion_test/xyz',received.append,10)
raw=CustomMsg();raw.header.frame_id='mid360s';raw.header.stamp.sec=123;raw.header.stamp.nanosec=456
raw.timebase=123000000456
raw.points=[CustomPoint(x=1.,y=2.,z=3.,reflectivity=42,offset_time=5000,line=1,tag=0x10),
            CustomPoint(x=float('nan'),y=0.,z=0.,offset_time=6000)]
raw.point_num=2;before=(raw.timebase,raw.point_num,[p.offset_time for p in raw.points])
child=subprocess.Popen([str(exe),'--ros-args','-p','input_topic:=/conversion_test/raw',
                        '-p','output_topic:=/conversion_test/xyz'])
try:
    deadline=time.monotonic()+10
    while not received and time.monotonic()<deadline:
        assert child.poll() is None,'Production converter exited'
        publisher.publish(raw);rclpy.spin_once(node,timeout_sec=.05)
    assert received, ('No converted pointcloud received; '
                      f'raw subscribers={publisher.get_subscription_count()}, '
                      f'XYZ publishers={node.count_publishers("/conversion_test/xyz")}')
    cloud=received[-1]
    assert cloud.header==raw.header and cloud.width==1 and cloud.height==1
    assert cloud.point_step==16 and [f.name for f in cloud.fields]==['x','y','z','intensity']
    assert struct.unpack('<ffff',bytes(cloud.data))==(1.,2.,3.,42.)
    assert (raw.timebase,raw.point_num,[p.offset_time for p in raw.points])==before
    print('PASS production converter preserves acquisition stamp/frame and input offsets, publishes finite XYZ/intensity, and keeps wire types on separate topics')
finally:
    child.send_signal(signal.SIGINT)
    try:child.wait(timeout=5)
    except subprocess.TimeoutExpired:child.kill();child.wait()
    node.destroy_node();rclpy.shutdown()
