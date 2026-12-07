import json
import numpy as np
from scipy.spatial.transform import Rotation

from .track import RibbonTrack, rot_z


class Raceline:
    """Raceline on a RibbonTrack: d*, chi*, v*, a* over s."""

    def __init__(self, track, s, d, chi, v, a) -> None:
        """
        track:      RibbonTrack representation of the racetrack
        s:          arc lengths
        d:          lateral deviations at s
        chi:        relative heading to the road tangent at s
        v:          speed at s
        a:          acceleration at s
        """
        self.track = track
        self.s = np.asarray(s, dtype=float)
        self.d = np.asarray(d, dtype=float)
        self.chi = np.asarray(chi, dtype=float)
        self.v = np.asarray(v, dtype=float)
        self.a = np.asarray(a, dtype=float)

    def positions(self):
        """Raceline points p(s, d*) in world coordinates."""
        return self.track.surface_point(self.s, self.d)

    def orientations(self):
        """Car orientation R(s) R_Z(chi*). Road frame turned by chi* about the road normal."""
        return self.track.frame(self.s) @ rot_z(self.chi)

    def save(self, path):
        data = dict(
            track=self.track.to_dict(),
            raceline=dict(s=self.s.tolist(), d=self.d.tolist(), chi=self.chi.tolist(),
                          v=self.v.tolist(), a=self.a.tolist()),
            derived=dict(positions=self.positions().tolist(),
                         quaternions=Rotation.from_matrix(self.orientations()).as_quat().tolist()),
        )
        with open(path, "w") as f:
            json.dump(data, f)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = json.load(f)
        return cls(RibbonTrack.from_dict(data["track"]), **data["raceline"])
