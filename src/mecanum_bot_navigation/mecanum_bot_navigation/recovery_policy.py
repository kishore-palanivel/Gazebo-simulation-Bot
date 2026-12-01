"""Recovery retry accounting independent of ROS and map update rate."""
class ProgressWatchdog:
    """Measure lack of progress only while navigation is requesting movement."""
    def __init__(self,timeout):
        self.timeout=timeout
        self.demand_since=None

    def blocked(self,now,last_progress,demand,deliberate_wait=False):
        if deliberate_wait or not demand:
            self.demand_since=None
            return False
        if self.demand_since is None:self.demand_since=now
        return now-max(last_progress,self.demand_since)>self.timeout


class RecoveryPolicy:
    def __init__(self, limit, stable_seconds=3.0, settle_seconds=.5):
        self.limit=limit
        self.stable_seconds=stable_seconds
        self.settle_seconds=settle_seconds
        self.total_entries=0
        self.consecutive_failures=0
        self.clear_since=None
        self.stable_since=None

    def enter(self):
        self.total_entries+=1
        self.clear_since=None
        self.stable_since=None

    def clear(self, valid, now):
        if not valid:
            self.clear_since=None
            return False
        if self.clear_since is None:self.clear_since=now
        return now-self.clear_since>=self.settle_seconds

    def failure(self):
        self.consecutive_failures+=1
        return self.consecutive_failures>=self.limit

    def normal_progress(self, now, moving):
        if not moving:
            self.stable_since=None
        elif self.stable_since is None:
            self.stable_since=now
        elif now-self.stable_since>=self.stable_seconds:
            self.consecutive_failures=0
