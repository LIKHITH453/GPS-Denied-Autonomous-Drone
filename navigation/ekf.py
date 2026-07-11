import threading
import numpy as np


class EKF:
    def __init__(self):
        self._lock = threading.Lock()
        self.dt = 0.02
        self.x = np.zeros(6)
        self.P = np.eye(6) * 10.0
        self.Q = np.diag([0.1, 0.1, 0.1, 0.5, 0.5, 0.5])
        self.R_pos = np.eye(3) * 0.09
        self.R_vel = np.eye(3) * 0.01

    def predict(self, ax, ay, az, dt=None):
        if dt is None:
            dt = self.dt
        with self._lock:
            F = np.eye(6)
            F[0, 3] = dt
            F[1, 4] = dt
            F[2, 5] = dt
            B = np.zeros((6, 3))
            B[3, 0] = dt
            B[4, 1] = dt
            B[5, 2] = dt
            u = np.array([ax, ay, az])
            self.x = F @ self.x + B @ u
            self.P = F @ self.P @ F.T + self.Q

    def update_position(self, px, py, pz):
        with self._lock:
            H = np.zeros((3, 6))
            H[0, 0] = 1
            H[1, 1] = 1
            H[2, 2] = 1
            z = np.array([px, py, pz])
            y = z - H @ self.x
            S = H @ self.P @ H.T + self.R_pos
            K = self.P @ H.T @ np.linalg.inv(S)
            self.x = self.x + K @ y
            self.P = (np.eye(6) - K @ H) @ self.P

    def update_velocity(self, vx, vy, vz):
        with self._lock:
            H = np.zeros((3, 6))
            H[0, 3] = 1
            H[1, 4] = 1
            H[2, 5] = 1
            z = np.array([vx, vy, vz])
            y = z - H @ self.x
            S = H @ self.P @ H.T + self.R_vel
            K = self.P @ H.T @ np.linalg.inv(S)
            self.x = self.x + K @ y
            self.P = (np.eye(6) - K @ H) @ self.P

    def get_state(self):
        with self._lock:
            return {
                "x": self.x[0],
                "y": self.x[1],
                "z": self.x[2],
                "vx": self.x[3],
                "vy": self.x[4],
                "vz": self.x[5],
            }

    def reset(self):
        with self._lock:
            self.x = np.zeros(6)
            self.P = np.eye(6) * 10.0
