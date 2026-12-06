# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Own eight-state EKF. No ROS, truth, simulator parameters, or navigation library."""
from dataclasses import dataclass
import heapq
import math
import numpy as np
from .protocol import wrap


@dataclass
class Settings:
    acceleration_psd_xy: float = 0.01
    acceleration_psd_z: float = 0.01
    position_psd: float = 0.0025
    yaw_psd: float = 1e-5
    bias_psd: float = 1e-8
    gps_gate: float = 16.266236  # chi-square(3), 99.9 percent
    vo_velocity_floor: float = 0.0036
    vo_yaw_floor: float = 0.0001
    initial_position_floor: float = 0.04
    initial_velocity_variance: float = 0.25
    initial_yaw_variance: float = 0.01
    initial_bias_variance: float = 0.0025
    # At 5 Hz, 100 stationary samples reduce 0.9 m GPS Z noise to ~0.09 m
    # standard error before the first published estimate fixes mission origin.
    initial_gps_samples: int = 100
    reorder_seconds: float = 0.05

    def __post_init__(self):
        for key, value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{key} must be positive and finite')
        if self.initial_gps_samples != int(self.initial_gps_samples):
            raise ValueError('initial_gps_samples must be an integer')


class Filter:
    """x = [x, y, z, vx, vy, vz, yaw, gyro_bias], ENU and radians."""
    def __init__(self, position, yaw, position_covariance, settings=None):
        self.settings = settings or Settings()
        self.x = np.zeros(8)
        self.x[:3], self.x[6] = position, wrap(yaw)
        s = self.settings
        self.P = np.diag([s.initial_position_floor]*3 +
                         [s.initial_velocity_variance]*3 +
                         [s.initial_yaw_variance, s.initial_bias_variance])
        self.P[:3, :3] += position_covariance
        self.check()

    def predict(self, dt, gyro, gyro_variance):
        if not math.isfinite(dt) or dt < 0 or not math.isfinite(gyro) or gyro_variance <= 0:
            raise ValueError('invalid prediction input')
        if dt == 0:
            return
        # Bound individual numerical steps for a long dropout; preserve elapsed time.
        if dt > 0.1:
            count = math.ceil(dt/0.1)
            for _ in range(count):
                self.predict(dt/count, gyro, gyro_variance)
            return
        F = np.eye(8)
        F[:3, 3:6] = np.eye(3)*dt
        F[6, 7] = -dt
        self.x[:3] += self.x[3:6]*dt
        self.x[6] = wrap(self.x[6] + (gyro-self.x[7])*dt)
        Q = np.zeros((8, 8))
        s = self.settings
        for axis, spectral in enumerate([s.acceleration_psd_xy]*2 + [s.acceleration_psd_z]):
            Q[axis, axis] = spectral*dt**3/3 + s.position_psd*dt
            Q[axis, axis+3] = Q[axis+3, axis] = spectral*dt**2/2
            Q[axis+3, axis+3] = spectral*dt
        Q[6, 6] = gyro_variance*dt**2 + s.yaw_psd*dt + s.bias_psd*dt**3/3
        Q[6, 7] = Q[7, 6] = -s.bias_psd*dt**2/2
        Q[7, 7] = s.bias_psd*dt
        self.P = F @ self.P @ F.T + Q
        self.check()

    @staticmethod
    def vo_model(x):
        c, s = math.cos(x[6]), math.sin(x[6])
        h = np.array([c*x[3]+s*x[4], -s*x[3]+c*x[4], x[5], x[6]])
        H = np.zeros((4, 8))
        H[:3, 3:6] = [[c, s, 0], [-s, c, 0], [0, 0, 1]]
        H[0, 6], H[1, 6] = -s*x[3]+c*x[4], -c*x[3]-s*x[4]
        H[3, 6] = 1
        return h, H

    def correct(self, residual, H, R, gate=None):
        S = H @ self.P @ H.T + R
        nis = float(residual @ np.linalg.solve(S, residual))
        if gate is not None and nis > gate:
            return False, nis
        K = np.linalg.solve(S, H @ self.P).T
        self.x += K @ residual
        self.x[6] = wrap(self.x[6])
        A = np.eye(8)-K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T  # Joseph form
        self.check()
        return True, nis

    def gps(self, value, covariance):
        H = np.zeros((3, 8))
        H[:, :3] = np.eye(3)
        return self.correct(value-self.x[:3], H, covariance, self.settings.gps_gate)

    def vo(self, value, covariance):
        h, H = self.vo_model(self.x)
        residual = value-h
        residual[3] = wrap(residual[3])
        R = covariance.copy()
        floors = [self.settings.vo_velocity_floor]*3 + [self.settings.vo_yaw_floor]
        for i, floor in enumerate(floors):
            R[i, i] = max(R[i, i], floor)
        return self.correct(residual, H, R)

    def check(self):
        self.P = (self.P+self.P.T)*0.5
        if not np.all(np.isfinite(self.x)) or not np.all(np.isfinite(self.P)):
            raise FloatingPointError('nonfinite state/covariance')
        # Cholesky also detects an invalid covariance before it can reach control.
        np.linalg.cholesky(self.P)


class Fusion:
    """Timestamp ordering and deliberate initialization shared by live and offline use.

    Hold back a small simulation-time window; equal stamps on different sensors
    are valid. Once committed, a late older observation is counted and discarded.
    """
    def __init__(self, settings=None):
        self.settings = settings or Settings()
        self.filter = None
        self.heap, self.seen = [], set()
        self.max_stamp, self.stamp = -1, -1
        self.gyro, self.gyro_variance = None, None
        self.last_vo = None
        self.initial_gps = []
        self.counts = dict(duplicate=0, late=0, gps_accepted=0, gps_rejected=0, vo=0, imu=0)
        self.last_sensor, self.last_nis = {}, {}
        self.rejections = []

    def add(self, measurement):
        m = measurement
        key = (m.kind, m.stamp)
        if key in self.seen:
            self.counts['duplicate'] += 1
            return []
        if m.stamp < self.stamp:
            self.counts['late'] += 1
            return []
        self.seen.add(key)
        priority = {'imu': 0, 'vo': 1, 'gps': 2}[m.kind]
        heapq.heappush(self.heap, (m.stamp, priority, m))
        self.max_stamp = max(self.max_stamp, m.stamp)
        return self.flush(self.max_stamp-int(self.settings.reorder_seconds*1e9))

    def flush(self, through=None):
        outputs = []
        through = self.max_stamp if through is None else through
        while self.heap and self.heap[0][0] <= through:
            _, _, m = heapq.heappop(self.heap)
            self.last_sensor[m.kind] = m.stamp
            if self.filter is not None:
                self.filter.predict((m.stamp-self.stamp)*1e-9, self.gyro, self.gyro_variance)
            self.stamp = m.stamp
            if m.kind == 'imu':
                self.gyro, self.gyro_variance = float(m.value[0]), float(m.covariance[0, 0])
                self.counts['imu'] += 1
            elif m.kind == 'vo':
                self.last_vo = m
                if self.filter is not None:
                    _, self.last_nis['vo'] = self.filter.vo(m.value, m.covariance)
                    self.counts['vo'] += 1
            elif self.filter is None:
                self.initial_gps.append(m)
                self.initial_gps = self.initial_gps[-self.settings.initial_gps_samples:]
            else:
                accepted, nis = self.filter.gps(m.value, m.covariance)
                self.last_nis['gps'] = nis
                self.counts['gps_accepted' if accepted else 'gps_rejected'] += 1
                if not accepted:
                    self.rejections.append(dict(stamp=m.stamp, nis=nis, threshold=self.settings.gps_gate))
            if (self.filter is None and len(self.initial_gps) >= self.settings.initial_gps_samples
                    and self.last_vo is not None and self.gyro is not None):
                n = len(self.initial_gps)
                position = np.mean([g.value for g in self.initial_gps], axis=0)
                covariance = sum(g.covariance for g in self.initial_gps)/n**2
                self.filter = Filter(position, self.last_vo.value[3], covariance, self.settings)
            if self.filter is not None:
                outputs.append((self.stamp, self.filter.x.copy(), self.filter.P.copy()))
        # Keep duplicate tracking bounded to the reorder window plus one second.
        cutoff = self.stamp-1_000_000_000
        self.seen = {key for key in self.seen if key[1] >= cutoff}
        return outputs
