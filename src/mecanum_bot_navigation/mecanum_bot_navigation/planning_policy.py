"""Goal commitment and route-change hysteresis, independent of ROS."""
import math


class GoalRetry:
    def __init__(self,interval=.75,failure_timeout=6.):
        self.interval=interval;self.failure_timeout=failure_timeout
        self.generation=0;self.last_attempt=-math.inf
        self.failed_since=None;self.failed_revision=None;self.fresh_failures=0

    def reset_failures(self):
        self.failed_since=None;self.failed_revision=None;self.fresh_failures=0

    def selected(self,now):
        self.generation+=1;self.last_attempt=now;self.reset_failures()

    def due(self,now):return now-self.last_attempt>=self.interval

    def attempted(self,now):self.last_attempt=now

    def failed(self,now,revision):
        if self.failed_since is None:self.failed_since=now
        if revision!=self.failed_revision:
            self.fresh_failures+=1;self.failed_revision=revision
        return now-self.failed_since>=self.failure_timeout and self.fresh_failures>=2


class RouteChangeGate:
    """Never debounce an immediate obstruction; confirm distant map changes."""
    def __init__(self,confirmations=2,settle_seconds=.5):
        self.confirmations=confirmations;self.settle_seconds=settle_seconds
        self.reset()

    def reset(self):
        self.blocked_since=None;self.last_revision=None;self.count=0

    def observe(self,blocked,immediate,revision,now):
        if not blocked:
            self.reset();return 'keep'
        if immediate:return 'replan'
        if self.blocked_since is None:self.blocked_since=now
        if revision!=self.last_revision:
            self.count+=1;self.last_revision=revision
        if self.count>=self.confirmations and now-self.blocked_since>=self.settle_seconds:return 'replan'
        return 'hold'
