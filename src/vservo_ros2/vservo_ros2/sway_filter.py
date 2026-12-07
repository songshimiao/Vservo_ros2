"""Base-frame tracking filter and separate raw-motion readiness, no ROS or SDK."""
from collections import deque
import numpy as np
from .point_target import xyz


class SwayFilter:
    def __init__(self, tau=.20, tracking_radius=.025, max_gap=.3, still_window=.8, still_span=.005):
        if not np.isfinite([tau, tracking_radius, max_gap, still_window, still_span]).all() or min(tau, tracking_radius, max_gap, still_window, still_span) <= 0:
            raise ValueError('Invalid sway policy')
        self.tau, self.radius, self.max_gap = tau, tracking_radius, max_gap
        self.window, self.still_span = still_window, still_span
        self.rows = deque(maxlen=40)
        self.filtered = None

    def invalidate(self, stamp):
        if self.rows and self.rows[-1][0] <= stamp:
            self.rows.clear()
            self.filtered = None

    def push(self, stamp, point):
        p = xyz(point)
        if self.rows and stamp <= self.rows[-1][0]:
            raise ValueError('Repeated/reversed cut frame')
        if self.rows and stamp-self.rows[-1][0] > self.max_gap:
            self.rows.clear(); self.filtered = None
        previous = self.rows[-1][0] if self.rows else stamp
        self.rows.append((stamp, p.copy()))
        while self.rows and stamp-self.rows[0][0] > self.window+1e-9:
            self.rows.popleft()
        latest = np.array([r[1] for r in list(self.rows)[-3:]])
        centre = np.median(latest, axis=0)
        if len(latest) < 3:
            return None
        if np.max(np.linalg.norm(latest-centre, axis=1)) > self.radius:
            self.filtered = None
            raise ValueError('Cut measurements exceed tracking sway radius')
        if self.filtered is None:
            self.filtered = centre
        else:
            alpha = 1-np.exp(-(stamp-previous)/self.tau)
            self.filtered = self.filtered+alpha*(centre-self.filtered)
        return self.filtered.copy()

    def status(self, now):
        rows = list(self.rows)
        fresh = bool(rows and 0 <= now-rows[-1][0] <= self.max_gap)
        span, speed, duration = None, None, 0.
        if rows:
            p = np.array([r[1] for r in rows])
            span = float(np.max(np.linalg.norm(p[:, None]-p[None, :], axis=2)))
            duration = rows[-1][0]-rows[0][0]
            if len(rows) >= 3 and duration > 0:
                t = np.array([r[0]-rows[-1][0] for r in rows])
                slope = np.linalg.lstsq(np.column_stack((t, np.ones(len(t)))), p, rcond=None)[0][0]
                speed = float(np.linalg.norm(slope))
        still = bool(fresh and len(rows) >= 5 and duration >= .7 and span <= self.still_span and speed is not None and speed <= .010)
        return dict(tracking_ready=bool(fresh and self.filtered is not None), visual_still=still,
                    samples=len(rows), span_mm=None if span is None else span*1000,
                    trend_mm_s=None if speed is None else speed*1000, window_s=duration,
                    tracking_radius_mm=self.radius*1000, still_span_mm=self.still_span*1000,
                    tau_s=self.tau, raw_motion_used=True)
