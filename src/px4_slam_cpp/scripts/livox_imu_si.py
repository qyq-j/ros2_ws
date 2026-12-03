#!/usr/bin/env python3
"""Convert Livox native acceleration in g to ROS SI; retain acquisition stamp."""
import copy
import math
import signal


def to_si(message, scale=9.80665, frame='mid360s_imu'):
    a, w = message.linear_acceleration, message.angular_velocity
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('IMU acceleration scale must be finite and positive')
    if not all(math.isfinite(v) for v in (a.x,a.y,a.z,w.x,w.y,w.z)):
        raise ValueError('Nonfinite native IMU sample')
    out=copy.deepcopy(message)
    out.header.frame_id=frame
    out.linear_acceleration.x*=scale
    out.linear_acceleration.y*=scale
    out.linear_acceleration.z*=scale
    out.linear_acceleration_covariance=[v*scale*scale for v in out.linear_acceleration_covariance]
    out.orientation_covariance[0]=-1.0  # Native Livox IMU has no attitude estimate.
    return out


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init();node=Node('livox_imu_si')
    source=node.declare_parameter('input_topic','/livox/imu_native').value
    target=node.declare_parameter('output_topic','/livox/imu').value
    scale=float(node.declare_parameter('acceleration_scale',9.80665).value)
    frame=node.declare_parameter('output_frame','mid360s_imu').value
    if source==target:raise ValueError('Native and SI IMU must use distinct topics')
    publisher=node.create_publisher(Imu,target,qos_profile_sensor_data)
    def receive(message):
        try:publisher.publish(to_si(message,scale,frame))
        except ValueError as error:node.get_logger().error(str(error),throttle_duration_sec=5.)
    subscription=node.create_subscription(Imu,source,receive,qos_profile_sensor_data)
    node.get_logger().info(f'Livox native IMU {source} -> SI {target}, scale={scale}; acquisition stamps unchanged')
    from rclpy.executors import ExternalShutdownException
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
