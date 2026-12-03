"""IMU propagation and pose updates with a local (right) attitude error."""

import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation


POSITION = slice(0, 3)
VELOCITY = slice(3, 6)
ATTITUDE = slice(6, 9)
ACCEL_BIAS = slice(9, 12)
GYRO_BIAS = slice(12, 15)
POSE = [0, 1, 2, 6, 7, 8]
IDENTITY = np.eye(15)


def skew(vector):
    x, y, z = vector
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def rotate_pose_covariance(covariance, rotation):
    transform = np.eye(6)
    transform[3:, 3:] = rotation
    return transform @ covariance @ transform.T


class Eskf:
    def __init__(self, position, attitude, covariance, initial_stddevs):
        self.position = position.copy()
        self.velocity = np.zeros(3)
        self.attitude = attitude
        self.accel_bias = np.zeros(3)
        self.gyro_bias = np.zeros(3)
        velocity_std, accel_bias_std, gyro_bias_std = initial_stddevs
        self.covariance = np.diag(np.repeat(
            [0.0, velocity_std**2, 0.0, accel_bias_std**2, gyro_bias_std**2], 3))
        self.covariance[np.ix_(POSE, POSE)] = rotate_pose_covariance(
            covariance, attitude.as_matrix().T)

    def predict(self, accel, gyro, dt, gravity, spectral_density):
        force = accel - self.accel_bias
        rate = gyro - self.gyro_bias
        midpoint = self.attitude * Rotation.from_rotvec(rate * (0.5 * dt))
        rotation = midpoint.as_matrix()
        acceleration = midpoint.apply(force) + gravity

        dynamics = np.zeros((15, 15))
        dynamics[POSITION, VELOCITY] = np.eye(3)
        dynamics[VELOCITY, ATTITUDE] = -rotation @ skew(force)
        dynamics[VELOCITY, ACCEL_BIAS] = -rotation
        dynamics[ATTITUDE, ATTITUDE] = -skew(rate)
        dynamics[ATTITUDE, GYRO_BIAS] = -np.eye(3)
        # Midpoint discretization of isotropic IMU white noise and bias walks.
        half_step = IDENTITY + (0.5 * dt) * dynamics
        transition = IDENTITY + dt * dynamics @ half_step
        noise = (half_step * spectral_density) @ half_step.T * dt
        covariance = transition @ self.covariance @ transition.T + noise

        self.position = self.position + dt * self.velocity + 0.5 * dt**2 * acceleration
        self.velocity = self.velocity + dt * acceleration
        self.attitude = self.attitude * Rotation.from_rotvec(rate * dt)
        self.covariance = 0.5 * (covariance + covariance.T)

    def correct_pose(self, position, attitude, covariance, nis_limit):
        residual = np.r_[position - self.position,
                         (self.attitude.inv() * attitude).as_rotvec()]
        local_covariance = rotate_pose_covariance(covariance, self.attitude.as_matrix().T)
        cross_covariance = self.covariance[:, POSE]
        innovation = cho_factor(cross_covariance[POSE, :] + local_covariance)
        nis = float(residual @ cho_solve(innovation, residual))
        if not np.isfinite(nis) or nis > nis_limit:
            raise ValueError(f'pose innovation too large (NIS {nis:.2f})')
        gain = cho_solve(innovation, cross_covariance.T).T
        delta = gain @ residual

        # Joseph update, then reset the covariance into the new attitude tangent.
        joseph = IDENTITY.copy()
        joseph[:, POSE] -= gain
        covariance = joseph @ self.covariance @ joseph.T + gain @ local_covariance @ gain.T
        reset = IDENTITY.copy()
        reset[ATTITUDE, ATTITUDE] -= 0.5 * skew(delta[ATTITUDE])
        covariance = reset @ covariance @ reset.T

        self.position = self.position + delta[POSITION]
        self.velocity = self.velocity + delta[VELOCITY]
        self.attitude = self.attitude * Rotation.from_rotvec(delta[ATTITUDE])
        self.accel_bias = self.accel_bias + delta[ACCEL_BIAS]
        self.gyro_bias = self.gyro_bias + delta[GYRO_BIAS]
        self.covariance = 0.5 * (covariance + covariance.T)
        return nis

    def pose_covariance(self):
        return rotate_pose_covariance(self.covariance[np.ix_(POSE, POSE)],
                                      self.attitude.as_matrix())