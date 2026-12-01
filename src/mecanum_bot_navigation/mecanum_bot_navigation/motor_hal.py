"""Motor protocol boundary. No physical transport is opened by this project."""
from abc import ABC,abstractmethod
import math

class MotorDriver(ABC):
    @abstractmethod
    def set_speeds(self,wheels,now):pass
    @abstractmethod
    def stop(self):pass
    @abstractmethod
    def healthy(self,now):pass
    def close(self):self.stop()

class MockMotorDriver(MotorDriver):
    """Speeds are commanded setpoints, NEVER measured odometry."""
    def __init__(self,timeout=.3):self.timeout=timeout;self.last_ack=-math.inf;self.command=[0.]*4;self.connected=True
    def set_speeds(self,wheels,now):
        if len(wheels)!=4 or not all(math.isfinite(v) for v in wheels):raise ValueError('Invalid motor command')
        if not self.connected:self.stop();raise ConnectionError('Mock communication loss')
        self.command=list(wheels);self.last_ack=now
    def stop(self):self.command=[0.]*4
    def healthy(self,now):
        ok=self.connected and 0<=now-self.last_ack<self.timeout
        if not ok:self.stop()
        return ok

class PhysicalMotorDriver(MotorDriver):
    def __init__(self,*args,**kwargs):
        raise RuntimeError('Physical output disabled: driver model, verified configuration and explicit motor approval required')
    def set_speeds(self,wheels,now):raise RuntimeError('Disabled')
    def stop(self):pass
    def healthy(self,now):return False

def serial_command(sequence,wheels,enabled=False):
    """Optional MCU protocol template, JSON line; firmware must ACK seq + measured feedback.
    No serial port is opened. Firmware requires independent watchdog and physical E-stop.
    """
    import json
    if len(wheels)!=4 or not all(math.isfinite(v) for v in wheels):raise ValueError('Invalid wheels')
    return (json.dumps({'seq':int(sequence),'enable':bool(enabled),'rad_s':list(wheels) if enabled else [0.]*4},allow_nan=False)+'\n').encode()
