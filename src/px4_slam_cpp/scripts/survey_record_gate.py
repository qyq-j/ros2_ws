"""Only open a new GNSS-denied survey after independent EKF/LIO is stable.

Read-only ROS gate. Does not publish setpoints, alter PX4 settings, or modify
existing survey logs. Monotonic-time window prevents "2s-after-start" resets
from contaminating a raw acquisition.
"""
import math
import time


def fields(text):
    return dict(part.split('=', 1) for part in text.split() if '=' in part)


def bridge_healthy(status):
    data = fields(status)
    try:
        return (data.get('state', '').startswith('PUBLISHING_LIO')
                and data.get('tracking') == '1'
                and data.get('fault_latched') == '0'
                and data.get('safety_fault_latched') == '0'
                and data.get('gravity_locked') == '1'
                and data.get('gravity_align_mode') == 'stationary_imu'
                and data.get('pose_frame_mode') == 'local_ned'
                and float(data.get('lio_hz', '0')) >= 7.0
                and 0 <= float(data.get('last_sample_age_s', '999')) < 0.25)
    except ValueError:
        return False


def vehicle_healthy(msg):
    return (msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid
            and msg.heading_good_for_control and not msg.dead_reckoning
            and all(math.isfinite(float(v)) for v in (msg.x, msg.y, msg.z,
                                                       msg.vx, msg.vy, msg.vz))
            and math.sqrt(msg.vx**2 + msg.vy**2 + msg.vz**2) < 0.35)


def reset_signature(msg):
    return (int(msg.xy_reset_counter), int(msg.z_reset_counter),
            int(msg.heading_reset_counter))


def wait_for_stable_ev(px4_namespace, stable_s=10.0, max_wait_s=90.0):
    import rclpy
    from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy

    rclpy.init()
    node = rclpy.create_node('gnssless_survey_record_gate')
    state = {'vlp': None, 'vlp_t': 0.0, 'status': None, 'status_t': 0.0,
             'armed': None, 'armed_t': 0.0}
    try:
        namespace = '/'+px4_namespace.strip('/') if px4_namespace.strip('/') else ''
        subscriptions = []
        subscriptions.append(node.create_subscription(
            VehicleLocalPosition, namespace+'/fmu/out/vehicle_local_position_v1',
            lambda m: state.update(vlp=m, vlp_t=time.monotonic()), qos_profile_sensor_data))
        subscriptions.append(node.create_subscription(
            VehicleStatus, namespace+'/fmu/out/vehicle_status_v1',
            lambda m: state.update(armed=(m.arming_state == 2), armed_t=time.monotonic()),
            qos_profile_sensor_data))
        subscriptions.append(node.create_subscription(
            String, '/lio/px4_ev_bridge_status',
            lambda m: state.update(status=m.data, status_t=time.monotonic()),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        deadline = time.monotonic() + max_wait_s
        good_since = None
        signature = None
        last_notice = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            pose = state['vlp']
            fresh = (pose is not None and now-state['vlp_t'] < 0.5
                     and state['status'] is not None and now-state['status_t'] < 2.0
                     and state['armed'] is False and now-state['armed_t'] < 2.0)
            healthy = (fresh and bridge_healthy(state['status']) and
                       vehicle_healthy(pose) and
                       node.count_publishers('/Odometry') == 1 and
                       node.count_publishers('/ego/odom') == 1 and
                       node.count_publishers(namespace+'/fmu/in/vehicle_visual_odometry') == 1)
            if healthy:
                current = reset_signature(pose)
                if good_since is None or current != signature:
                    good_since = now
                    signature = current
                if now - good_since >= stable_s:
                    print('RECORDING_PRECHECK_PASSED',
                          'stable_s=', round(now-good_since, 1),
                          'reset_counters=', signature,
                          'ev_hz=', fields(state['status']).get('lio_hz'),
                          flush=True)
                    return
            else:
                good_since = None
                signature = None
            if now-last_notice >= 5.0:
                last_notice = now
                print('WAIT_RECORDING_PRECHECK',
                      'healthy=', bool(healthy),
                      'vlp=', bool(pose and vehicle_healthy(pose)),
                      'bridge=', bool(state['status'] and bridge_healthy(state['status'])),
                      'disarmed=', state['armed'] is False,
                      flush=True)
        raise RuntimeError('Timed out waiting for 10s stable, disarmed GNSSless EV/EKF2; '
                           'do not open recording or bypass the reference-reset guard')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
