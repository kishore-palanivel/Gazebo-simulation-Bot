"""Bounded pose continuity checks with explicit diagnostic reasons."""
import math

class PoseMonitor:
    def __init__(self, max_speed=1.5, max_yaw_rate=2., slack=.15,
                 same_stamp_translation=1e-6, same_stamp_yaw=1e-6):
        self.max_speed = max_speed
        self.max_yaw = max_yaw_rate
        self.slack = slack
        self.same_stamp_translation = same_stamp_translation
        self.same_stamp_yaw = same_stamp_yaw
        self.previous = None
        self.reason = ''
        self.details = {}

    def observe(self, pose, stamp):
        self.reason = ''
        self.details = {}
        if not all(math.isfinite(v) for v in (*pose, stamp)):
            self.reason = 'nonfinite'
            return False
        if self.previous is None:
            self.previous = (tuple(pose), stamp)
            return True
        old, when = self.previous
        dt = stamp-when
        if dt < -1e-9:
            self.reason = 'time_reversed'
            return False
        heading = abs(math.atan2(math.sin(pose[2]-old[2]), math.cos(pose[2]-old[2])))
        displacement = math.dist(pose[:2], old[:2])
        self.details = dict(dt_s=dt, translation_m=displacement, yaw_rad=heading)
        if dt <= 1e-9:
            # Odometry permits roundoff only. SLAM's correction and broadcast
            # timestamp can update independently; its caller supplies bounded
            # correction tolerances. Keep the first pose as the anchor so a
            # stream at one timestamp cannot accumulate unlimited movement.
            okay = displacement <= self.same_stamp_translation and heading <= self.same_stamp_yaw
            self.reason = '' if okay else 'same_stamp_changed'
            return okay
        okay = displacement <= self.max_speed*dt+self.slack and heading <= self.max_yaw*dt+.15
        if okay:
            self.previous = (tuple(pose), stamp)
        else:
            self.reason = 'jump'
        return okay


def slam_correction_monitor():
    # map->odom is a mapping correction, not physical robot motion. Apply the
    # existing correction slack even when its broadcast stamp hasn't advanced.
    return PoseMonitor(max_speed=.5, max_yaw_rate=1., slack=.3,
                       same_stamp_translation=.3, same_stamp_yaw=.15)
