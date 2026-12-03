#!/usr/bin/env python3
"""LIO-primary asynchronous LIO/VIO fusion with an IMU-driven ESKF.

FAST-LIO is the primary pose update.  OpenVINS is an optional correction:
a missing, late or rejected VIO measurement never stops the LIO output.
The node only stops publishing when neither source has produced an accepted
measurement for the configured timeout.
"""
from collections import deque
from copy import copy
import json
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from eskf import Eskf


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


def pose(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    xyz = np.array([p.x, p.y, p.z])
    quaternion = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(xyz).all() or not np.isfinite(quaternion).all() or np.linalg.norm(quaternion) < 0.5:
        raise ValueError('invalid pose')
    return xyz, Rotation.from_quat(quaternion)


def covariance(message, variance):
    matrix = np.diag(variance) if variance.size else np.array(message.pose.covariance).reshape(6, 6)
    if not np.isfinite(matrix).all() or not np.allclose(matrix, matrix.T, atol=1e-9):
        raise ValueError('invalid pose covariance')
    matrix = 0.5 * (matrix + matrix.T)
    np.linalg.cholesky(matrix)
    return matrix


class ImuCoverageError(ValueError):
    pass


class Fusion(Node):
    def __init__(self):
        super().__init__('uav_vio_fusion')

        def param(name, value):
            return self.declare_parameter(name, value).value

        self.confirmed = bool(param('inputs_share_body', False))
        self.max_input_age = float(param('max_input_age_s', 0.4))
        self.lio_timeout = float(param('lio_timeout_s', 0.3))
        self.vio_timeout = float(param('vio_timeout_s', 0.3))
        self.lio_output_timeout = float(param('lio_output_timeout_s', 0.25))
        self.reorder_window = float(param('reorder_window_s', 0.025))
        self.max_vio_lag = float(param('max_vio_lag_s', 0.05))
        self.max_vio_lead = float(param('max_vio_lead_s', 0.05))
        self.vio_reacquire_position = float(param('vio_reacquire_position_m', 0.2))
        self.vio_reacquire_rotation = float(param('vio_reacquire_rotation_rad', 0.1))
        self.vio_reacquire_samples = int(param('vio_reacquire_samples', 3))
        self.allow_vio_only = bool(param('allow_vio_only', True))

        self.position_limit = float(param('max_position_error_m', 0.5))
        self.rotation_limit = float(param('max_rotation_error_rad', 0.2))
        self.nis_limit = float(param('pose_nis_limit', 22.46))
        self.max_imu_gap = float(param('max_imu_gap_s', 0.05))
        self.gravity_reference = str(param('gravity_reference', 'lio'))
        if self.gravity_reference not in ('lio', 'vio'):
            raise ValueError('gravity_reference must be lio or vio')
        gravity = float(param('gravity_mps2', 9.81))
        self.gravity = np.array([0.0, 0.0, -gravity])
        self.covariance_scales = (
            float(param('lio_covariance_scale', 2.0)), float(param('vio_covariance_scale', 2.0)))
        self.child_frames = (
            str(param('lio_child_frame', 'body')), str(param('vio_child_frame', 'imu0')))
        self.expected_imu_frame = str(param('imu_frame_id', ''))
        self.initial_stddevs = (
            float(param('initial_velocity_stddev', 0.5)),
            float(param('initial_accel_bias_stddev', 0.2)),
            float(param('initial_gyro_bias_stddev', 0.02)),
        )
        imu_noise = np.array([
            float(param('accel_noise_density', 0.02)),
            float(param('gyro_noise_density', 0.002)),
            float(param('accel_bias_random_walk', 0.001)),
            float(param('gyro_bias_random_walk', 0.0001)),
        ])
        # Kept for configuration compatibility.  Pairing is no longer required.
        self.pair_skew_hint = float(param('max_pair_skew_s', 0.025))

        positive = (self.lio_timeout, self.vio_timeout, self.lio_output_timeout,
                    self.max_input_age, self.position_limit, self.rotation_limit,
                    self.nis_limit, self.max_imu_gap, gravity, *self.initial_stddevs,
                    *imu_noise)
        if not all(np.isfinite(x) and x > 0 for x in positive):
            raise ValueError('fusion limits and noise parameters must be positive and finite')
        nonnegative = (self.reorder_window, self.max_vio_lag, self.max_vio_lead,
                       self.vio_reacquire_position, self.vio_reacquire_rotation)
        if not all(np.isfinite(x) and x >= 0 for x in nonnegative):
            raise ValueError('reorder/lag/reacquire parameters must be finite and non-negative')
        if not all(np.isfinite(x) and x >= 1 for x in self.covariance_scales):
            raise ValueError('pose covariance scales must be finite and at least 1')
        if self.vio_reacquire_samples < 1:
            raise ValueError('vio_reacquire_samples must be at least 1')

        self.spectral_density = np.repeat(np.r_[0.0, imu_noise**2], 3)
        self.variances = []
        for name in ('lio_pose_variances', 'vio_pose_variances'):
            values = np.array(param(name, [0.0] * 6), dtype=float)
            if values.shape == (6,) and not values.any():
                values = np.array([])
            if values.size and (values.size != 6 or not np.isfinite(values).all() or (values <= 0).any()):
                raise ValueError(name + ' must contain six positive variances')
            self.variances.append(values)

        self.filter = None
        self.filter_stamp = None
        self.anchor = None
        self.output_frame = None
        self.output_child = None
        self.lio_frames = None
        self.vio_frames = None
        self.imu_frame = None

        self.last_lio_received = None
        self.last_vio_received = None
        self.last_lio_stamp = None
        self.last_vio_stamp = None
        self.last_lio_update = None
        self.last_vio_update = None
        self.last_output_time = None
        self.last_output_source = None
        self.last_lio_nis = None
        self.last_vio_nis = None
        self.last_position_error = None
        self.last_rotation_error = None
        self.last_source_skew = None
        self.last_reject = None

        self.vio_active = False
        self.vio_reacquiring = False
        self.vio_reacquire_count = 0
        self.gravity_aligned = False
        self.invalidated = False
        self.health = dict(state='WAITING_FOR_LIO')

        self.imu = deque(maxlen=2048)
        self.pending = []
        self.counters = dict(
            lio_received=0, vio_received=0, lio_updates=0, vio_updates=0,
            lio_late=0, vio_late=0, vio_lead=0, lio_rejected=0, vio_rejected=0,
            vio_gaps=0, vio_reacquire_pending=0, vio_reacquired=0,
            vio_frame_resets=0, vio_without_lio=0, queue_drop=0,
            imu_rejects=0, vio_imu_gap=0,
        )

        self.output = self.create_publisher(Odometry, '/uav_vio/fused_odom', 10)
        self.status = self.create_publisher(String, '/uav_vio/fusion_status', 10)
        self.imu_sub = self.create_subscription(
            Imu, str(param('imu_topic', '/sim/imu')), self.receive_imu, qos_profile_sensor_data)
        self.lio_sub = self.create_subscription(
            Odometry, str(param('lio_topic', '/btc/odom')), self.receive_lio,
            qos_profile_sensor_data)
        self.vio_sub = self.create_subscription(
            Odometry, str(param('vio_topic', '/odom')), self.receive_vio,
            qos_profile_sensor_data)
        self.drain_timer = self.create_timer(0.01, self.drain)
        self.report_timer = self.create_timer(0.2, self.report)

    # ---------------------------------------------------------------- intake
    def receive_imu(self, message):
        if self.invalidated:
            return
        stamp = stamp_ns(message)
        accel, gyro = message.linear_acceleration, message.angular_velocity
        values = np.array([accel.x, accel.y, accel.z, gyro.x, gyro.y, gyro.z])
        if (stamp <= 0 or not np.isfinite(values).all() or
                message.linear_acceleration_covariance[0] == -1 or
                message.angular_velocity_covariance[0] == -1):
            return
        frame = message.header.frame_id
        if self.expected_imu_frame and frame != self.expected_imu_frame:
            self.counters['imu_rejects'] += 1
            self.health = dict(state='REJECTED', reason='unexpected IMU frame ID')
            return
        if self.imu and (stamp < self.imu[-1][0] or frame != self.imu_frame):
            self.invalidate('IMU frame changed or timestamp moved backward')
            return
        if self.imu and stamp == self.imu[-1][0]:
            return
        self.imu_frame = frame
        self.imu.append((stamp, values))
        self.drain()

    def receive_lio(self, message):
        if self.invalidated:
            return
        if not self.confirmed:
            self.health = dict(state='WAITING_FOR_BODY_FRAME_CONFIRMATION')
            return
        stamp = stamp_ns(message)
        frames = message.header.frame_id, message.child_frame_id
        if not all(frames) or message.child_frame_id != self.child_frames[0]:
            if self.filter is not None:
                self.invalidate('LIO frame changed')
            else:
                self.health = dict(state='REJECTED', reason='unexpected LIO frame IDs')
            return
        if self.lio_frames and frames != self.lio_frames:
            self.invalidate('LIO frame changed')
            return
        if stamp <= 0:
            return
        if self.last_lio_received is not None and stamp < self.last_lio_received:
            self.invalidate('LIO timestamp moved backward')
            return
        if self.last_lio_received == stamp:
            return
        self.last_lio_received = stamp
        self.lio_frames = frames
        self.counters['lio_received'] += 1
        self.enqueue(stamp, 0, 'lio', message)

    def receive_vio(self, message):
        if self.invalidated:
            return
        if not self.confirmed:
            self.health = dict(state='WAITING_FOR_BODY_FRAME_CONFIRMATION')
            return
        stamp = stamp_ns(message)
        frames = message.header.frame_id, message.child_frame_id
        if not all(frames) or message.child_frame_id != self.child_frames[1]:
            self.reset_vio('unexpected VIO frame IDs')
            return
        if stamp <= 0:
            return
        if self.vio_frames and frames != self.vio_frames:
            self.vio_frames = frames
            self.reset_vio('VIO frame changed')
        if self.last_vio_received is not None and stamp < self.last_vio_received:
            self.vio_frames = frames
            self.reset_vio('VIO timestamp moved backward')
        if self.last_vio_received == stamp:
            return
        self.last_vio_received = stamp
        self.vio_frames = frames
        self.counters['vio_received'] += 1
        self.enqueue(stamp, 1, 'vio', message)

    # ----------------------------------------------------------------- queue
    def enqueue(self, stamp, order, kind, message):
        self.pending.append((stamp, order, time.monotonic(), kind, message))
        if len(self.pending) > 32:
            self.pending.pop(0)
            self.counters['queue_drop'] += 1
        self.pending.sort(key=lambda item: (item[0], item[1]))
        self.drain()

    def drain(self):
        if self.invalidated:
            self.pending.clear()
            return
        now = time.monotonic()
        while self.pending:
            stamp, order, arrival, kind, message = self.pending[0]
            if len(self.pending) < 32 and now - arrival < self.reorder_window:
                return
            self.pending.pop(0)
            if self.filter is None:
                if kind == 'lio':
                    self.initialize_lio(message)
                else:
                    self.counters['vio_without_lio'] += 1
                continue
            if kind == 'lio' and stamp <= self.filter_stamp:
                self.counters['lio_late'] += 1
                continue
            try:
                if kind == 'lio':
                    self.process_lio(message, stamp)
                else:
                    self.process_vio(message, stamp)
            except ImuCoverageError as error:
                if kind == 'lio':
                    self.invalidate(str(error))
                else:
                    self.counters['vio_imu_gap'] += 1
                    self.last_reject = dict(source='VIO', reason=str(error),
                                            stamp=stamp * 1e-9)
            except (ValueError, np.linalg.LinAlgError) as error:
                if kind == 'lio':
                    self.counters['lio_rejected'] += 1
                else:
                    self.counters['vio_rejected'] += 1
                self.last_reject = dict(source=kind.upper(), reason=str(error),
                                        stamp=stamp * 1e-9)
                self.health = dict(state='LIO_ONLY' if kind == 'vio' else 'REJECTED',
                                   reason=str(error))

    # -------------------------------------------------------------- updates
    def initialize_lio(self, message):
        if not self.imu:
            self.health = dict(state='WAITING_FOR_IMU')
            return
        stamp = stamp_ns(message)
        p, r = pose(message)
        c = covariance(message, self.variances[0]) * self.covariance_scales[0]
        self.filter = Eskf(p, r, c, self.initial_stddevs)
        self.filter_stamp = stamp
        self.output_frame = message.header.frame_id
        self.output_child = message.child_frame_id
        self.lio_frames = (message.header.frame_id, message.child_frame_id)
        self.last_lio_stamp = stamp
        self.last_lio_update = time.monotonic()
        self.last_lio_nis = None
        self.anchor = None
        self.vio_active = False
        self.vio_reacquiring = False
        self.vio_reacquire_count = 0
        self.counters['lio_updates'] += 1
        self.trim_imu()
        self.health = dict(state='LIO_ONLY', detail='initialized from LIO')
        self.publish(message, 'LIO', 'LIO_ONLY')

    def process_lio(self, message, stamp):
        if self.lio_frames and (message.header.frame_id, message.child_frame_id) != self.lio_frames:
            self.invalidate('LIO frame changed')
            return
        p, r = pose(message)
        c = covariance(message, self.variances[0]) * self.covariance_scales[0]
        candidate = copy(self.filter)
        self.predict_between(candidate, self.filter_stamp, stamp)
        try:
            nis = candidate.correct_pose(p, r, c, self.nis_limit)
        except ValueError as error:
            self.counters['lio_rejected'] += 1
            self.last_reject = dict(source='LIO', reason=str(error), stamp=stamp * 1e-9)
            self.health = dict(state='REJECTED', reason='LIO update rejected')
            return
        self.filter = candidate
        self.filter_stamp = stamp
        self.last_lio_stamp = stamp
        self.last_lio_update = time.monotonic()
        self.last_lio_nis = nis
        self.counters['lio_updates'] += 1
        self.trim_imu()
        state = 'FUSED' if self.vio_active and not self.vio_reacquiring and self.vio_recent() else 'LIO_ONLY'
        self.publish(message, 'LIO', state)

    def process_vio(self, message, stamp):
        p, r = pose(message)
        c = covariance(message, self.variances[1]) * self.covariance_scales[1]

        if self.anchor is None:
            if stamp < self.filter_stamp - self.max_vio_lag * 1e9:
                self.counters['vio_late'] += 1
                return
            candidate = copy(self.filter)
            if stamp > self.filter_stamp:
                self.predict_between(candidate, self.filter_stamp, stamp)
            rotation = candidate.attitude * r.inv()
            translation = candidate.position - rotation.apply(p)
            self.anchor = (rotation, translation)
            if self.gravity_reference == 'vio' and not self.gravity_aligned:
                self.gravity = rotation.apply(self.gravity)
                self.gravity_aligned = True
            self.vio_active = True
            self.vio_reacquiring = False
            self.vio_reacquire_count = 0
            self.last_vio_stamp = stamp
            self.last_vio_update = time.monotonic()
            self.last_vio_nis = None
            self.counters['vio_updates'] += 1
            self.health = dict(state='LIO_ONLY', detail='VIO aligned')
            return

        rotation, translation = self.anchor
        p_vio = rotation.apply(p) + translation
        r_vio = rotation * r

        # VIO must not advance the filter while LIO is alive.  It may only
        # advance when LIO has actually stopped publishing.
        if stamp > self.filter_stamp + self.max_vio_lead * 1e9:
            if self.allow_vio_only and not self.lio_recent(self.lio_output_timeout):
                self.apply_vio_only(message, stamp, p_vio, r_vio, c, rotation)
            else:
                self.counters['vio_lead'] += 1
            return

        if stamp < self.filter_stamp - self.max_vio_lag * 1e9:
            self.counters['vio_late'] += 1
            return

        self.last_position_error = float(np.linalg.norm(p_vio - self.filter.position))
        self.last_rotation_error = float((r_vio * self.filter.attitude.inv()).magnitude())
        self.last_source_skew = abs(stamp - self.filter_stamp)
        if (self.last_position_error > self.position_limit or
                self.last_rotation_error > self.rotation_limit):
            self.reject_vio('VIO disagreement')
            return

        if self.vio_reacquiring:
            self.vio_reacquire_count += 1
            if self.vio_reacquire_count < self.vio_reacquire_samples:
                self.counters['vio_reacquire_pending'] += 1
                return
            self.vio_reacquiring = False
            self.vio_reacquire_count = 0
            self.counters['vio_reacquired'] += 1

        candidate = copy(self.filter)
        try:
            nis = candidate.correct_pose(p_vio, r_vio, self.vio_covariance(c, rotation),
                                         self.nis_limit)
        except ValueError as error:
            self.counters['vio_rejected'] += 1
            self.last_reject = dict(source='VIO', reason=str(error), stamp=stamp * 1e-9)
            self.vio_reacquiring = True
            self.vio_reacquire_count = 0
            self.health = dict(state='LIO_ONLY', reason='VIO update rejected')
            return
        self.filter = candidate
        self.last_vio_stamp = stamp
        self.last_vio_update = time.monotonic()
        self.last_vio_nis = nis
        self.vio_active = True
        self.vio_reacquire_count = 0
        self.counters['vio_updates'] += 1
        self.trim_imu()
        self.health = dict(state='FUSED' if self.vio_recent() else 'LIO_ONLY')

    def apply_vio_only(self, message, stamp, p_vio, r_vio, c, rotation):
        self.last_position_error = float(np.linalg.norm(p_vio - self.filter.position))
        self.last_rotation_error = float((r_vio * self.filter.attitude.inv()).magnitude())
        self.last_source_skew = abs(stamp - self.filter_stamp)
        if (self.last_position_error > self.position_limit or
                self.last_rotation_error > self.rotation_limit):
            self.reject_vio('VIO disagreement before VIO_ONLY')
            return
        candidate = copy(self.filter)
        try:
            self.predict_between(candidate, self.filter_stamp, stamp)
            nis = candidate.correct_pose(p_vio, r_vio, self.vio_covariance(c, rotation),
                                         self.nis_limit)
        except (ImuCoverageError, ValueError, np.linalg.LinAlgError) as error:
            self.counters['vio_rejected'] += 1
            self.last_reject = dict(source='VIO', reason=str(error), stamp=stamp * 1e-9)
            self.vio_reacquiring = True
            self.vio_reacquire_count = 0
            return
        self.filter = candidate
        self.filter_stamp = stamp
        self.last_vio_stamp = stamp
        self.last_vio_update = time.monotonic()
        self.last_vio_nis = nis
        self.vio_active = True
        self.vio_reacquiring = False
        self.vio_reacquire_count = 0
        self.counters['vio_updates'] += 1
        self.trim_imu()
        self.health = dict(state='VIO_ONLY', detail='LIO is stale')
        self.publish(message, 'VIO', 'VIO_ONLY')

    def reject_vio(self, reason):
        self.counters['vio_rejected'] += 1
        self.last_reject = dict(source='VIO', reason=reason,
                                stamp=(self.last_vio_stamp or 0) * 1e-9)
        self.vio_reacquiring = True
        self.vio_reacquire_count = 0
        self.health = dict(state='LIO_ONLY', reason=reason)

    def reset_vio(self, reason):
        self.anchor = None
        self.vio_active = False
        self.vio_reacquiring = True
        self.vio_reacquire_count = 0
        self.last_vio_stamp = None
        self.last_vio_update = None
        self.last_vio_nis = None
        self.counters['vio_frame_resets'] += 1
        self.last_reject = dict(source='VIO', reason=reason, stamp=0.0)
        self.health = dict(state='LIO_ONLY', reason=reason)

    # -------------------------------------------------------------- helpers
    def vio_covariance(self, covariance, rotation):
        basis = np.kron(np.eye(2), rotation.as_matrix())
        return basis @ covariance @ basis.T

    def vio_recent(self):
        return self.last_vio_update is not None and \
            time.monotonic() - self.last_vio_update <= self.vio_timeout

    def lio_recent(self, timeout):
        return self.last_lio_update is not None and \
            time.monotonic() - self.last_lio_update <= timeout

    def predict_between(self, candidate, start, end):
        if start == end:
            return
        if not self.imu:
            raise ImuCoverageError('no IMU samples')
        if self.imu[0][0] > start:
            raise ImuCoverageError('IMU history no longer covers the last filter state')
        for (left_stamp, left), (right_stamp, right) in zip(self.imu, list(self.imu)[1:]):
            segment_start, segment_end = max(start, left_stamp), min(end, right_stamp)
            if segment_end <= segment_start:
                continue
            sample_dt = (right_stamp - left_stamp) * 1e-9
            if sample_dt > self.max_imu_gap:
                raise ImuCoverageError('IMU gap exceeds max_imu_gap_s')
            fraction = ((segment_start - left_stamp) + (segment_end - left_stamp)) * 0.5 / (right_stamp - left_stamp)
            midpoint = left + fraction * (right - left)
            candidate.predict(midpoint[:3], midpoint[3:], (segment_end - segment_start) * 1e-9,
                              self.gravity, self.spectral_density)
            if segment_end == end:
                return
        raise ImuCoverageError('IMU history does not reach the pose timestamp')

    def trim_imu(self):
        while len(self.imu) > 1 and self.imu[1][0] <= self.filter_stamp:
            self.imu.popleft()

    def publish(self, source_message, source, state):
        if self.filter is None or self.output_frame is None:
            return
        message = Odometry()
        message.header.frame_id = self.output_frame
        message.header.stamp = source_message.header.stamp
        message.child_frame_id = self.output_child
        p = message.pose.pose.position
        p.x, p.y, p.z = self.filter.position.tolist()
        q = message.pose.pose.orientation
        q.x, q.y, q.z, q.w = self.filter.attitude.as_quat().tolist()
        message.pose.covariance = self.filter.pose_covariance().reshape(-1).tolist()
        message.twist = source_message.twist
        self.output.publish(message)
        self.last_output_time = time.monotonic()
        self.last_output_source = source
        self.health = dict(state=state)

    def invalidate(self, reason):
        self.invalidated = True
        self.pending.clear()
        self.health = dict(state='RESET_REQUIRED', reason=reason)

    # --------------------------------------------------------------- status
    def report(self):
        self.drain()
        now = time.monotonic()
        lio_age = None if self.last_lio_update is None else now - self.last_lio_update
        vio_age = None if self.last_vio_update is None else now - self.last_vio_update
        if self.vio_active and not self.vio_reacquiring and \
                (vio_age is None or vio_age > self.vio_timeout):
            self.vio_reacquiring = True
            self.vio_reacquire_count = 0
            self.counters['vio_gaps'] += 1
            self.last_reject = dict(source='VIO', reason='VIO gap', stamp=0.0)

        lio_ok = lio_age is not None and lio_age <= self.lio_timeout
        vio_ok = vio_age is not None and vio_age <= self.vio_timeout
        if self.invalidated:
            state = 'RESET_REQUIRED'
        elif not self.confirmed:
            state = 'WAITING_FOR_BODY_FRAME_CONFIRMATION'
        elif self.filter is None:
            state = 'WAITING_FOR_LIO'
        elif lio_ok and self.vio_reacquiring:
            state = 'LIO_ONLY'
        elif lio_ok and vio_ok:
            state = 'FUSED'
        elif lio_ok:
            state = 'LIO_ONLY'
        elif vio_ok and self.allow_vio_only and not self.vio_reacquiring:
            state = 'VIO_ONLY'
        else:
            state = 'STALE'
        output_age = None if self.last_output_time is None else now - self.last_output_time
        if state not in ('RESET_REQUIRED', 'WAITING_FOR_LIO', 'WAITING_FOR_BODY_FRAME_CONFIRMATION') \
                and (output_age is None or output_age > self.max_input_age):
            state = 'STALE'

        if self.invalidated:
            lio_state = vio_state = 'RESET'
        else:
            lio_state = 'OK' if lio_ok else ('WAITING' if lio_age is None else 'STALE')
            if not self.vio_active and vio_age is None:
                vio_state = 'WAITING'
            elif self.vio_reacquiring:
                vio_state = 'REACQUIRING'
            elif vio_ok:
                vio_state = 'OK'
            else:
                vio_state = 'STALE'

        skew = None
        if self.last_lio_stamp is not None and self.last_vio_stamp is not None:
            skew = abs(self.last_lio_stamp - self.last_vio_stamp) * 1e-6
        pair_skew = skew if (lio_ok and vio_ok) else None
        health = dict(
            state=state, output_source=self.last_output_source,
            lio_state=lio_state, vio_state=vio_state,
            lio_age_ms=None if lio_age is None else round(lio_age * 1e3, 1),
            vio_age_ms=None if vio_age is None else round(vio_age * 1e3, 1),
            last_output_age_ms=None if output_age is None else round(output_age * 1e3, 1),
            source_skew_ms=None if skew is None else round(skew, 3),
            pair_skew_ms=None if pair_skew is None else round(pair_skew, 3),
            position_m=None if self.last_position_error is None else round(self.last_position_error, 4),
            rotation_rad=None if self.last_rotation_error is None else round(self.last_rotation_error, 5),
            lio_nis=None if self.last_lio_nis is None else round(self.last_lio_nis, 4),
            vio_nis=None if self.last_vio_nis is None else round(self.last_vio_nis, 4),
            last_reject=self.last_reject,
            **self.counters)
        self.health = health
        self.status.publish(String(data=json.dumps(health)))


def main():
    rclpy.init()
    node = Fusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
