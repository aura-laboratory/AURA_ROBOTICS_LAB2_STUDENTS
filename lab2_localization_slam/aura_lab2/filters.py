"""Wheel odometry and joint EKF-SLAM prediction, augmentation and correction."""

from math import cos, sin

import numpy as np

from .model import integrate, wheel_motion, wrap

INITIAL_COVARIANCE = np.diag([0.02, 0.02, 0.01]) ** 2
PROCESS_COVARIANCE = np.diag([0.018, 0.018, 0.009]) ** 2


def reference_model(state, landmark_offset):
    delta = state[landmark_offset:landmark_offset + 2] - state[:2]
    distance = np.linalg.norm(delta)
    if distance < 1e-8:
        return None
    dx, dy = delta
    prediction = np.array([distance, wrap(np.arctan2(dy, dx) - state[2])])
    position_derivative = np.array([delta / distance, np.array([-dy, dx]) / distance ** 2])
    jacobian = np.zeros((2, len(state)))
    jacobian[:, :2] = -position_derivative
    jacobian[1, 2] = -1.0
    jacobian[:, landmark_offset:landmark_offset + 2] = position_derivative
    return prediction, jacobian


class SlamFilter:
    def __init__(self, observation_model):
        self.state = np.zeros(3)
        self.covariance = INITIAL_COVARIANCE.copy()
        self.landmark_ids = []
        self.observation_model = observation_model

    def predict(self, distance, turn):
        heading = self.state[2] + turn / 2
        jacobian = np.eye(len(self.state))
        jacobian[0, 2] = -distance * sin(heading)
        jacobian[1, 2] = distance * cos(heading)
        self.state[:3] = integrate(self.state[:3], distance, turn)
        self.covariance = jacobian @ self.covariance @ jacobian.T
        self.covariance[:3, :3] += PROCESS_COVARIANCE

    def initialize_landmark(self, landmark_id, measurement, noise):
        distance, bearing = measurement
        angle = self.state[2] + bearing
        c, s = cos(angle), sin(angle)
        position = self.state[:2] + distance * np.array([c, s])
        pose_jacobian = np.array([[1, 0, -distance * s], [0, 1, distance * c]])
        noise_jacobian = np.array([[c, -distance * s], [s, distance * c]])
        cross = pose_jacobian @ self.covariance[:3, :]
        variance = cross[:, :3] @ pose_jacobian.T + noise_jacobian @ noise @ noise_jacobian.T
        self.covariance = np.block([[self.covariance, cross.T], [cross, variance]])
        self.state = np.concatenate((self.state, position))
        self.landmark_ids.append(landmark_id)

    def observe(self, landmark_id, measurement, noise):
        if landmark_id not in self.landmark_ids:
            self.initialize_landmark(landmark_id, measurement, noise)
            return
        offset = 3 + 2 * self.landmark_ids.index(landmark_id)
        model = self.observation_model(self.state, offset)
        if model is None:
            return
        prediction, jacobian = model
        innovation = measurement - prediction
        innovation[1] = wrap(innovation[1])
        cross = self.covariance @ jacobian.T
        gain = np.linalg.solve(jacobian @ cross + noise, cross.T).T
        self.state += gain @ innovation
        self.state[2] = wrap(self.state[2])
        residual = np.eye(len(self.state)) - gain @ jacobian
        self.covariance = residual @ self.covariance @ residual.T + gain @ noise @ gain.T
        self.covariance = (self.covariance + self.covariance.T) / 2


class Localizer:
    def __init__(self, odometry_method, measurement_scale):
        self.wheel = np.zeros(3)
        self.reference = SlamFilter(reference_model)
        self.odometry_method = odometry_method
        self.measurement_scale = measurement_scale

    def step(self, left, right, observations):
        distance, turn = wheel_motion(left, right)
        self.wheel = integrate(self.wheel, distance, turn, self.odometry_method)
        self.reference.predict(distance, turn)
        for landmark_id, measurement, noise in observations:
            self.reference.observe(landmark_id, measurement, noise * self.measurement_scale)
