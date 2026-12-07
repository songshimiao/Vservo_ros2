"""Single dry harvest geometry/trajectory; no DO calls or robot transport."""
import numpy as np

TCP_Z_M = .20
BLIND_DISTANCE_M = .10
BLIND_SPEED_M_S = .10


def blind_endpoint(hover):
    hover = np.asarray(hover, float)
    if hover.shape != (4, 4) or not np.isfinite(hover).all():
        raise ValueError('Invalid harvest hover pose')
    end = hover.copy()
    end[:3, 3] += BLIND_DISTANCE_M*end[:3, 2]
    return end


class BlindTrajectory:
    def __init__(self, joints, start, end):
        self.joints = np.asarray(joints, float)
        self.start, self.end = np.asarray(start, float), np.asarray(end, float)
        if self.joints.ndim != 2 or self.joints.shape[1] != 6 or len(self.joints) < 2 or not np.isfinite(self.joints).all():
            raise ValueError('Invalid checked blind path')
        delta = self.end[:3, 3]-self.start[:3, 3]
        self.length = float(np.linalg.norm(delta))
        if not .095 <= self.length <= .105:
            raise ValueError('Blind path must be nominally 100 mm from hover')
        self.axis = delta/self.length
        self.progress = 0.

    def advance(self, dt, actual, speed):
        if not np.isfinite([dt, speed]).all() or dt < 0 or not 0 < speed <= BLIND_SPEED_M_S:
            raise ValueError('Invalid blind timing/speed')
        measured = float(np.dot(np.asarray(actual)[:3, 3]-self.start[:3, 3], self.axis))
        # Never let the reference outrun measured motion by more than 5 mm.
        next_progress = min(self.length, self.progress+speed*min(dt, .05), max(0., measured)+.005)
        self.progress = max(self.progress, next_progress)
        position = self.progress/self.length*(len(self.joints)-1)
        index = min(len(self.joints)-2, int(position))
        fraction = position-index
        return (1-fraction)*self.joints[index]+fraction*self.joints[index+1]


class HoverReadiness:
    """Require distinct fresh frames and hover dwell after raw-motion stillness."""
    def __init__(self):
        self.source = None
        self.since = self.last_stamp = None
        self.count = 0

    def update(self, source, stamp, still, hover):
        if not still or not hover or source not in ('eih', 'eth'):
            self.source, self.since, self.last_stamp, self.count = None, None, None, 0
            return False
        if source != self.source or self.last_stamp is not None and stamp < self.last_stamp:
            self.since = self.last_stamp = None
            self.count = 0
        self.source = source
        if self.since is None:
            self.since = stamp
        if self.last_stamp is None or stamp > self.last_stamp:
            self.count += 1
            self.last_stamp = stamp
        return self.count >= 3 and stamp-self.since >= .3
