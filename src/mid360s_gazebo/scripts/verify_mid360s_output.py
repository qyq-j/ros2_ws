#!/usr/bin/env python3
"""Read-only validation of simulated Mid360S CustomMsg + IMU timestamps."""
import argparse
import json
import math
import statistics
import time


def check_custom(msg, max_range):
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    errors = []
    if msg.timebase != stamp:
        errors.append('HEADER_TIMEBASE_MISMATCH')
    if msg.point_num != len(msg.points):
        errors.append('POINT_NUM_MISMATCH')
    if not msg.header.frame_id:
        errors.append('EMPTY_FRAME_ID')
    offsets = [p.offset_time for p in msg.points]
    if offsets and (any(a > b for a, b in zip(offsets, offsets[1:]))
                    or max(offsets) > 110000000):
        errors.append('NONMONOTONIC_OR_OVERSIZED_POINT_OFFSETS')
    for p in msg.points:
        if not all(math.isfinite(float(v)) for v in (p.x, p.y, p.z)):
            errors.append('NONFINITE_POINT')
            break
        distance = math.sqrt(p.x*p.x + p.y*p.y + p.z*p.z)
        if not .099 <= distance <= max_range + .001:
            errors.append('POINT_OUTSIDE_RANGE')
            break
        elevation = math.degrees(math.atan2(p.z, math.hypot(p.x, p.y)))
        if not -7.1 <= elevation <= 52.1:
            errors.append('POINT_OUTSIDE_VERTICAL_FOV')
            break
    return errors


def assess_stationary_imu(samples, window_s=1.0):
    """Mirror FAST-LIO's static-init acceleration/gyro gate (diagnostic only).

    Each sample is (header_stamp_ns, acceleration_norm_mps2, gyro_norm_radps).
    For a true stationary test, every sample in a full last-second window
    must satisfy both thresholds; no thresholds or flight control are changed.
    """
    if not samples:
        return dict(status='NO_IMU_SAMPLES', count=0)
    last_ns = samples[-1][0]
    window = [entry for entry in samples
              if last_ns - int(window_s * 1e9) <= entry[0] <= last_ns]
    acc = [entry[1] for entry in window]
    gyro = [entry[2] for entry in window]
    acceleration_failures = sum(
        not math.isfinite(a) or abs(a - 9.80665) > .5 for a in acc)
    gyro_failures = sum(
        not math.isfinite(g) or g > .05 for g in gyro)
    failed = sum(
        not math.isfinite(a) or not math.isfinite(g)
        or abs(a - 9.80665) > .5 or g > .05
        for a, g in zip(acc, gyro))
    full = (len(window) >= 100 and
            (window[-1][0] - window[0][0]) >= int(window_s * 1e9) - 10000000)
    status = ('INSUFFICIENT_WINDOW' if not full else
              'REJECTED_BY_FASTLIO_STATIONARY_GATE' if failed else
              'STATIONARY_GATE_PASS')
    return dict(status=status, count=len(window),
                window_duration_s=(window[-1][0]-window[0][0])*1e-9,
                acceleration_norm_mps2_median=statistics.median(acc),
                gyro_norm_radps_median=statistics.median(gyro),
                accel_min_mps2=min(acc), accel_max_mps2=max(acc),
                gyro_min_radps=min(gyro), gyro_max_radps=max(gyro),
                rejected_acceleration_samples=acceleration_failures,
                rejected_gyro_samples=gyro_failures,
                rejected_samples=failed,
                required_accel_norm_mps2=9.80665,
                tolerance_accel_mps2=.5, tolerance_gyro_radps=.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lidar-topic', default='/livox/lidar')
    parser.add_argument('--imu-topic', default='/livox/imu')
    parser.add_argument('--frames', type=int, default=10)
    parser.add_argument('--timeout-s', type=float, default=30.)
    parser.add_argument('--range-max', type=float, default=100.)
    args = parser.parse_args()
    if not (1 <= args.frames <= 100 and 2 <= args.timeout_s <= 300 and
            .1 < args.range_max <= 100.):
        parser.error('Invalid frames, timeout or range')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import Imu

    rclpy.init(args=[])
    node = Node('mid360s_output_validation')
    stamps, imu_stamps = [], []
    sizes, spans, errors = [], [], []
    imu_vectors = []
    def on_cloud(message):
        errors.extend(check_custom(message, args.range_max))
        stamps.append(message.header.stamp.sec*10**9+message.header.stamp.nanosec)
        sizes.append(int(message.point_num))
        spans.append(max((p.offset_time for p in message.points), default=0)*1e-6)

    def on_imu(message):
        stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
        imu_stamps.append(stamp)
        a, g = message.linear_acceleration, message.angular_velocity
        a_norm = math.sqrt(a.x*a.x + a.y*a.y + a.z*a.z)
        g_norm = math.sqrt(g.x*g.x + g.y*g.y + g.z*g.z)
        imu_vectors.append((stamp, a_norm, g_norm))

    # Keep references: ROS2 subscriptions are destroyed if released.
    subscriptions = [
        node.create_subscription(CustomMsg, args.lidar_topic, on_cloud,
                                 qos_profile_sensor_data),
        node.create_subscription(Imu, args.imu_topic, on_imu,
                                 qos_profile_sensor_data),
    ]
    deadline = time.monotonic() + args.timeout_s
    try:
        while rclpy.ok() and time.monotonic() < deadline and len(stamps) < args.frames:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        del subscriptions
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    lidar_dt = [(b-a)*1e-9 for a,b in zip(stamps, stamps[1:])]
    imu_dt = [(b-a)*1e-9 for a,b in zip(imu_stamps, imu_stamps[1:])]
    if len(stamps) < args.frames:
        errors.append('LIDAR_FRAMES_BELOW_REQUEST')
    if not imu_stamps:
        errors.append('IMU_NOT_RECEIVED')
    if any(x <= 0 for x in lidar_dt+imu_dt):
        errors.append('TIMESTAMP_NONMONOTONIC')
    report = {
        'frames':len(stamps), 'imu_samples':len(imu_stamps),
        'point_count_median':statistics.median(sizes) if sizes else None,
        'point_offset_span_ms_median':statistics.median(spans) if spans else None,
        'lidar_period_s_median':statistics.median(lidar_dt) if lidar_dt else None,
        'imu_period_s_median':statistics.median(imu_dt) if imu_dt else None,
        'stationary_imu_gate':assess_stationary_imu(imu_vectors),
        'errors':sorted(set(errors)), 'format_compatible':not errors,
        'scan_pattern_hardware_equivalent':False,
        'note':'Schema and timebase checks only; requires actual Gazebo ray/IMU playback and independent geometry validation.'}
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if not errors else 2)


if __name__ == '__main__':
    main()
