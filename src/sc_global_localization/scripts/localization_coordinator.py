#!/usr/bin/env python3
"""Coordinate global SC initialization and existing localizer ICP tracking."""
import json,time,signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Bool,Empty
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from recovery_policy import RecoveryPolicy
class Coordinator(Node):
 def __init__(self):
  super().__init__('localization_coordinator')
  self.policy=RecoveryPolicy(float(self.declare_parameter('health_timeout',2.5).value),float(self.declare_parameter('initialization_timeout',10.0).value))
  self.map_frame=self.declare_parameter('map_frame','map').value
  self.last_stamp=None;self.minimum_seed_stamp=0;self.last_frame=None;self.published=None
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.control=self.create_publisher(Bool,'/sc/search_enabled',qos)
  self.status=self.create_publisher(String,'/localization/mode',qos)
  self.seed_pub=self.create_publisher(PoseStamped,'/localization/initial_offset',10)
  self.reset_local=self.create_publisher(Empty,'/localization/reset',10)
  self.reset_global=self.create_publisher(Empty,'/sc/reset_search',10)
  self.health_sub=self.create_subscription(String,'/localization/status',self.health,qos)
  self.reset_sub=self.create_subscription(Empty,'/localization/reset',self.reset,10)
  self.seed_sub=self.create_subscription(PoseStamped,'/sc/global_offset',self.seed,10)
  self.odom_sub=self.create_subscription(Odometry,self.declare_parameter('odom_topic','/btc/odom').value,self.odom,10)
  self.timer=self.create_timer(.2,self.tick);self.report()
 def report(self):
  if self.published!=self.policy.search:
   m=Bool();m.data=self.policy.search;self.control.publish(m);self.published=m.data
  m=String();m.data=json.dumps(dict(state=self.policy.state,global_search_enabled=self.policy.search,localizer=self.policy.health,flight_output=False));self.status.publish(m)
 def health(self,m):
  try:h=json.loads(m.data)
  except (ValueError,TypeError):return
  self.policy.update(h,time.monotonic());self.report()
 def reset(self,m):
  self.minimum_seed_stamp=self.last_stamp or 0
  self.reset_global.publish(Empty());self.policy.recover();self.report()
 def seed(self,m):
  stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
  if stamp<self.minimum_seed_stamp or (self.last_stamp is not None and stamp>self.last_stamp+1000000000):return
  p=m.pose;values=[p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
  if m.header.frame_id!=self.map_frame or not np.isfinite(values).all() or np.linalg.norm(values[3:])<.5:return
  if not self.policy.seed(time.monotonic()):return
  self.seed_pub.publish(m);self.report();self.get_logger().info('Handed map-to-odom offset to localizer; waiting for fresh tracking results')
 def odom(self,m):
  stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
  if self.last_stamp is not None and (stamp<self.last_stamp or m.header.frame_id!=self.last_frame):
   self.reset_local.publish(Empty());self.reset_global.publish(Empty());self.policy.recover();self.report()
  self.last_stamp=stamp;self.last_frame=m.header.frame_id
 def tick(self):self.policy.tick(time.monotonic());self.report()
def main():
 rclpy.init();n=Coordinator()
 try:rclpy.spin(n)
 except (KeyboardInterrupt,ExternalShutdownException):pass
 finally:
  signal.signal(signal.SIGINT,signal.SIG_IGN)
  n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
