"""XYZ-only target policy. Rotation is commanded approach geometry, never measured pose."""
import numpy as np


def xyz(value):
    p = np.asarray(value, dtype=float)
    if p.shape != (3,) or not np.isfinite(p).all():
        raise ValueError('Expected finite metric XYZ')
    return p


class PointApproach:
    """Latch a base-frame approach ray and minimum-change roll until monitor restart."""
    def __init__(self, distance=0.30, deadband=0.003):
        if not np.isfinite([distance, deadband]).all() or not 0.10 <= distance <= 0.60 or not 0 <= deadband <= 0.01:
            raise ValueError('Invalid point approach distance/deadband')
        self.distance, self.deadband = distance, deadband
        self.rotation = self.point = None

    def desired(self, point, current):
        p = xyz(point)
        current = np.asarray(current, float)
        if current.shape != (4, 4) or not np.isfinite(current).all():
            raise ValueError('Invalid current flange')
        rotation = self.rotation
        if rotation is None:
            z = p-current[:3, 3]
            norm = np.linalg.norm(z)
            if norm < 0.05:
                raise ValueError('Point too close to define approach direction')
            z /= norm
            # Project current flange X onto the new transverse plane; avoid singularity.
            x = current[:3, 0]-z*np.dot(z, current[:3, 0])
            if np.linalg.norm(x) < 1e-5:
                x = current[:3, 1]-z*np.dot(z, current[:3, 1])
            if np.linalg.norm(x) < 1e-5:
                raise ValueError('Cannot define approach roll')
            x /= np.linalg.norm(x)
            rotation = np.column_stack((x, np.cross(z, x), z))
        held = self.point if self.point is not None and np.linalg.norm(p-self.point) <= self.deadband else p
        out = np.eye(4)
        out[:3, :3] = rotation
        out[:3, 3] = held-self.distance*rotation[:, 2]
        return out

    def accept(self, desired):
        # Commit only after the caller's workspace check; never latch a rejected goal.
        self.rotation = desired[:3, :3].copy()
        self.point = desired[:3, 3]+self.distance*self.rotation[:, 2]


class PointIdentity:
    """Conservative base-space continuity lock, retained through occlusion/home.

    This is a spatial association gate, not proof of anatomical identity. Multiple
    fruit detections are rejected upstream. Restart monitor to intentionally change fruit.
    """
    def __init__(self, radius=0.06):
        if not np.isfinite(radius) or not 0.01 <= radius <= 0.10:
            raise ValueError('Invalid point association radius')
        self.radius = radius
        self.anchor = None
        self.stamp = -np.inf

    def check(self, point):
        p = xyz(point)
        if self.anchor is not None and np.linalg.norm(p-self.anchor) > self.radius:
            raise ValueError('Cut point differs from locked target by more than %.0f mm' % (self.radius*1000))

    def accept(self, point, stamp):
        self.check(point)
        if stamp > self.stamp:
            self.anchor, self.stamp = xyz(point).copy(), stamp
