import numpy as np

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


class Track:
    def __init__(self, wp):
        # Track length is the last waypoint s
        self.track_length = wp[-1, 0]
        self.wp = wp.copy()
        # Adds +-2kπ such that the difference between adjacent angles is never greater than π
        self.wp[:, 3] = np.unwrap(self.wp[:, 3])

    def _interp(self, s, column):
        return np.interp(s % self.track_length, self.wp[:, 0], self.wp[:, column])

    def curvature(self, s):
        return self._interp(s, 4)

    def d_left(self, s):
        return self._interp(s, 5)

    def d_right(self, s):
        return self._interp(s, 6)

    def speed(self, s):
        return self._interp(s, 7)

    def psi(self, s):
        return self._interp(s, 3)

    def xy(self, s, d=0.0):
        x, y, psi = self._interp(s, 1), self._interp(s, 2), self._interp(s, 3)
        return x - d * np.sin(psi), y + d * np.cos(psi)


def load_waypoints(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))

    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/global_waypoints':
            msg = deserialize_message(data, get_message(types[topic]))
            wp = np.array([(w.s_m, w.x_m, w.y_m, w.psi_rad, w.kappa_radpm, w.d_left, w.d_right, w.vx_mps)
                           for w in msg.wpnts])
            break

    return wp
