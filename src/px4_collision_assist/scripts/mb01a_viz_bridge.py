#!/usr/bin/env python3
"""Visualization-only bridge: FAST-LIO body pose -> MB-01A body marker and map alignment.

- Never writes PX4 topics and never feeds an estimator.
- Initial survey only: lock map->camera_init using near-synchronous PX4 /odom and
  FAST-LIO /Odometry. For historical map reuse, turn alignment off.
- Publish a separate viz body TF so the PX4 odom->base_link TF is untouched.
"""
import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, StaticTransformBroadcaster, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def normq(q):
    n = math.sqrt(sum(x*x for x in q))
    return tuple(x/n for x in q) if n > 1e-10 and math.isfinite(n) else None


def qm(a, b):
    w,x,y,z = a; W,X,Y,Z = b
    return (w*W-x*X-y*Y-z*Z, w*X+x*W+y*Z-z*Y,
            w*Y-x*Z+y*W+z*X, w*Z+x*Y-y*X+z*W)


def qc(q): return (q[0], -q[1], -q[2], -q[3])


def rot(q, p):
    w,x,y,z = q
    vx,vy,vz = p
    uv = (y*vz-z*vy, z*vx-x*vz, x*vy-y*vx)
    uuv = (y*uv[2]-z*uv[1], z*uv[0]-x*uv[2], x*uv[1]-y*uv[0])
    return tuple(v+2*(w*a+b) for v,a,b in zip(p,uv,uuv))


def compose(a, b):
    p,q = a; v,r = b
    vr = rot(q,v)
    return (tuple(p[i]+vr[i] for i in range(3)), normq(qm(q,r)))


def inv(t):
    p,q = t
    qi=qc(q); v=rot(qi,p)
    return (tuple(-x for x in v),qi)


def pose(msg):
    p=msg.pose.pose.position; q=msg.pose.pose.orientation
    qq=normq((q.w,q.x,q.y,q.z))
    pp=(p.x,p.y,p.z)
    return (pp,qq) if qq and all(math.isfinite(a) for a in pp) else None


def ts(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9


def set_pose(dst, t):
    p,q=t
    dst.position.x,dst.position.y,dst.position.z=p
    dst.orientation.w,dst.orientation.x,dst.orientation.y,dst.orientation.z=q


def tfmsg(parent, child, stamp, t):
    out=TransformStamped();out.header.frame_id=parent;out.child_frame_id=child
    out.header.stamp=stamp
    p,q=t
    out.transform.translation.x,out.transform.translation.y,out.transform.translation.z=p
    out.transform.rotation.w,out.transform.rotation.x,out.transform.rotation.y,out.transform.rotation.z=q
    return out


def mount_from_xyzrpy(data):
    x,y,z,r,p,yaw=[float(a) for a in data]
    if not all(math.isfinite(a) for a in (x,y,z,r,p,yaw)):
        raise ValueError('Nonfinite base_to_lio_body')
    cr,sr=math.cos(r/2),math.sin(r/2)
    cp,sp=math.cos(p/2),math.sin(p/2)
    cy,sy=math.cos(yaw/2),math.sin(yaw/2)
    q=(cy*cp*cr+sy*sp*sr, cy*cp*sr-sy*sp*cr,
       sy*cp*sr+cy*sp*cr, sy*cp*cr-cy*sp*sr)
    return ((x,y,z),normq(q))


class VizBridge(Node):
    def __init__(self):
        super().__init__('mb01a_viz_bridge')
        self.declare_parameter('lio_odom_topic','/Odometry')
        self.declare_parameter('px4_odom_topic','/odom')
        self.declare_parameter('map_frame','map')
        self.declare_parameter('lio_frame','camera_init')
        self.declare_parameter('viz_body_frame','mb01a_viz_base_link')
        self.declare_parameter('survey_align_map',True)
        self.declare_parameter('max_alignment_time_delta_s',0.25)
        self.declare_parameter('base_to_lio_body',[0.08,0.0,0.12,0.0,0.122173048,0.0])
        get=lambda k:self.get_parameter(k).value
        self.map_frame=get('map_frame');self.lio_frame=get('lio_frame')
        self.viz_frame=get('viz_body_frame');self.survey_align=bool(get('survey_align_map'))
        self.max_dt=float(get('max_alignment_time_delta_s'))
        self.mount=mount_from_xyzrpy(get('base_to_lio_body'))
        self.last_lio=None; self.last_px4=None; self.locked=False
        self.last_path_t=None;self.path=deque(maxlen=1200)
        qos=QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self,spin_thread=False)
        self.tf_broadcaster=TransformBroadcaster(self)
        self.static_broadcaster=StaticTransformBroadcaster(self)
        self.pose_pub=self.create_publisher(Odometry,'/mb01a/viz/odom',10)
        self.path_pub=self.create_publisher(Path,'/mb01a/viz/path',qos)
        self.model_pub=self.create_publisher(MarkerArray,'/mb01a/viz/model',qos)
        self.lio_sub=self.create_subscription(Odometry,get('lio_odom_topic'),self.lio_cb,qos_profile_sensor_data)
        self.px4_sub=self.create_subscription(Odometry,get('px4_odom_topic'),self.px4_cb,qos_profile_sensor_data)
        self.status_sub=self.create_subscription(String,'/fastlio/tracking_status',self.status_cb,qos)
        self.tracking_status='UNKNOWN'
        self.create_timer(0.5,self.try_align)
        self.create_timer(1.0,self.publish_markers)
        self.get_logger().info('MB-01A visualization bridge; survey_align_map=%s; never publishes PX4 control' % self.survey_align)

    def status_cb(self,m):
        self.tracking_status=m.data.strip()

    def px4_cb(self,m):
        t=pose(m)
        if t is not None:self.last_px4=(ts(m),t)

    def lio_cb(self,m):
        if m.header.frame_id!=self.lio_frame:return
        body=pose(m)
        if body is None:return
        base=compose(body,inv(self.mount))
        stamp=m.header.stamp
        self.last_lio=(ts(m),body)
        self.tf_broadcaster.sendTransform(tfmsg(self.lio_frame,self.viz_frame,stamp,base))
        out=Odometry()
        out.header=m.header
        out.child_frame_id=self.viz_frame
        set_pose(out.pose.pose,base)
        self.pose_pub.publish(out)
        at=ts(m)
        if self.last_path_t is None or at-self.last_path_t>=0.25:
            a=PoseStamped();a.header=out.header;set_pose(a.pose,base)
            self.path.append(a);self.last_path_t=at
            p=Path();p.header=out.header;p.poses=list(self.path)
            self.path_pub.publish(p)

    def try_align(self):
        if self.locked or not self.survey_align:return
        # An existing map alignment must win: do not publish a competing TF.
        if self.buffer.can_transform(self.map_frame,self.lio_frame,Time()):
            self.locked=True
            self.get_logger().warn('map->camera_init already resolvable: will NOT override existing TF')
            return
        if self.tracking_status!='TRACKING_OK' or not self.last_lio or not self.last_px4:return
        lt,lc=self.last_lio;pt,pb=self.last_px4
        if not math.isfinite(lt) or not math.isfinite(pt) or abs(lt-pt)>self.max_dt:return
        # Existing survey launch provides map->odom identity and PX4 /odom in odom.
        # T_map_camera = T_map_base(PX4) * T_base_LIO * inv(T_camera_LIO).
        # Lock once during initialization; do not track PX4 during the mission.
        transform=compose(compose(pb,self.mount),inv(lc))
        msg=tfmsg(self.map_frame,self.lio_frame,self.get_clock().now().to_msg(),transform)
        self.static_broadcaster.sendTransform(msg)
        self.locked=True
        self.get_logger().info('Locked initial map->camera_init alignment using synchronized PX4 and LIO odometry (dt=%.3fs)' % abs(lt-pt))

    def publish_markers(self):
        if self.last_lio is None:return
        markers=[]
        # All shapes are anchored to visual-only base frame, never the PX4 base_link.
        def item(idx,typ,position,size,color):
            m=Marker();m.header.frame_id=self.viz_frame;m.header.stamp=self.get_clock().now().to_msg()
            m.ns='mb01a_airframe';m.id=idx;m.type=typ;m.action=Marker.ADD
            m.pose.position.x = float(position[0])
            m.pose.position.y = float(position[1])
            m.pose.position.z = float(position[2])
            m.pose.orientation.w=1.0
            m.scale.x,m.scale.y,m.scale.z=size
            m.color.r,m.color.g,m.color.b,m.color.a=color
            m.frame_locked=True;m.lifetime.sec=0;m.lifetime.nanosec=0
            markers.append(m)
        item(0,Marker.CUBE,(0,0,0),(.37,.22,.09),(.26,.31,.38,.95))
        item(1,Marker.CUBE,(.25,0,0),(.15,.12,.07),(.99,.45,.10,1.0)) # nose
        item(2,Marker.CUBE,(0,0,0),(.50,.06,.025),(.15,.22,.29,.92))
        item(3,Marker.CUBE,(0,0,0),(.06,.50,.025),(.15,.22,.29,.92))
        for i in range(4):
            x=.23 if i//2==0 else -.23
            y=.23 if i%2==0 else -.23
            item(4+i,Marker.CYLINDER,(x,y,.035),(.23,.23,.014),(.28,.79,.87,.90))
        self.model_pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init(); node=VizBridge()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
