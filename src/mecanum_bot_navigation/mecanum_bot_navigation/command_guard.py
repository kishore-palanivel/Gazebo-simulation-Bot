"""Independent command expiry, sensor checks and compatible SLAM TF timing."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException
from .localization_health import PoseMonitor, slam_correction_monitor
from .lidar import scan_valid, safe_velocity, translational_observability


def sanitized_command(msg, max_speed, max_yaw_rate):
    result = Twist()
    v = (msg.linear.x, msg.linear.y, msg.angular.z)
    if not all(math.isfinite(x) for x in v):
        return result
    factor = min(1., max_speed / max(math.hypot(*v[:2]), 1e-12))
    result.linear.x = v[0] * factor
    result.linear.y = v[1] * factor
    result.angular.z = max(-max_yaw_rate, min(max_yaw_rate, v[2]))
    return result


def command_is_fresh(now, last_command, last_scan, command_timeout, sensor_timeout, estop):
    return not estop and 0 <= now-last_command < command_timeout and 0 <= now-last_scan < sensor_timeout


class CommandGuard(Node):
    def __init__(self):
        super().__init__('command_guard')
        defaults = dict(command_timeout=.3, sensor_timeout=1., max_speed=.45,
                        max_yaw_rate=.7, footprint_length=.35, footprint_width=.35,
                        clearance=.05, deceleration=.6, minimum_observability=.005,
                        mount_x=0., mount_y=0., mount_yaw=0.,
                        slam_tf_future_tolerance=.25, odom_tf_future_tolerance=.02)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        for name in ('command_timeout', 'sensor_timeout', 'max_speed', 'max_yaw_rate',
                     'footprint_length', 'footprint_width', 'clearance', 'deceleration'):
            if not math.isfinite(self.p(name)) or self.p(name) <= 0:
                raise ValueError('Positive finite guard parameter required: ' + name)
        for name in ('slam_tf_future_tolerance', 'odom_tf_future_tolerance'):
            if not math.isfinite(self.p(name)) or self.p(name) < 0:
                raise ValueError('Finite nonnegative TF tolerance required: ' + name)
        self.last_command = self.last_scan = -math.inf
        self.command = Twist()
        self.estop = False
        self.estop_reason = ''
        self.latched_fault = None
        self.scan = None
        self.scan_reason = 'scan_missing'
        self.pose_monitor = PoseMonitor()
        self.correction_monitor = slam_correction_monitor()
        self.pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.status = self.create_publisher(String, '/safety/status', 10)
        self.stop_reason = 'initializing'
        self.last_status = -math.inf
        self.diagnostics = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Twist, '/mission/cmd_vel', self.on_command, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_service(SetBool, '/mission/emergency_stop', self.set_estop)
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02, self.tick, clock=self.clock)

    def p(self, name):
        return self.get_parameter(name).value

    def on_command(self, msg):
        self.command = sanitized_command(msg, self.p('max_speed'), self.p('max_yaw_rate'))
        self.last_command = time.monotonic()

    def on_scan(self, msg):
        valid = msg.header.frame_id == 'laser_frame' and scan_valid(
            msg, self.get_clock().now().nanoseconds*1e-9, self.p('sensor_timeout'))
        observable = translational_observability(msg) if valid else 0.
        self.scan_reason = ('scan_invalid' if not valid else
                            'scan_unobservable' if observable < self.p('minimum_observability') else 'ready')
        if self.scan_reason == 'ready':
            self.scan = msg
            self.last_scan = time.monotonic()
        else:
            self.scan = None
            self.last_scan = -math.inf
            self.pub.publish(Twist())

    def set_estop(self, req, res):
        self.estop = req.data
        self.estop_reason = 'operator_estop' if req.data else ''
        self.command = Twist()
        self.last_command = -math.inf
        self.pub.publish(Twist())
        if not req.data:
            self.latched_fault = None
            self.pose_monitor = PoseMonitor()
            self.correction_monitor = slam_correction_monitor()
        res.success = True
        res.message = 'Latched' if req.data else 'Released; fresh command required'
        return res

    def report(self, reason, details, now):
        changed = reason != getattr(self, 'stop_reason', '')
        self.stop_reason = reason
        self.diagnostics = dict(reason=reason, enabled=reason == 'ready', latched=self.estop, **details)
        self.diagnostics['latched_fault'] = getattr(self, 'latched_fault', None)
        if changed or now-getattr(self, 'last_status', -math.inf) >= .5:
            # JSON uses null for unavailable ages, never Infinity/NaN.
            payload = {k: (None if isinstance(v, float) and not math.isfinite(v) else v)
                       for k, v in self.diagnostics.items()}
            self.status.publish(String(data=json.dumps(payload, allow_nan=False)))
            self.last_status = now
            if changed and reason != 'ready' and any((self.command.linear.x, self.command.linear.y, self.command.angular.z)):
                self.get_logger().warn('Safety stop: ' + reason)

    def tick(self):
        now = time.monotonic()
        ros_now = self.get_clock().now()
        details = dict(command_age_s=now-self.last_command, scan_receipt_age_s=now-self.last_scan)
        reasons = []
        if self.estop:
            reasons.append(getattr(self, 'estop_reason', '') or 'emergency_stop')
        if not 0 <= now-self.last_command < self.p('command_timeout'):
            reasons.append('command_timeout')
        if self.scan is None:
            reason=getattr(self, 'scan_reason', 'scan_missing')
            reasons.append(reason if reason!='ready' else 'scan_missing')
        elif not 0 <= now-self.last_scan < self.p('sensor_timeout'):
            reasons.append('scan_timeout')
        elif not scan_valid(self.scan, ros_now.nanoseconds*1e-9, self.p('sensor_timeout')):
            reasons.append('scan_stamp_or_data_invalid')
        for parent, child, limit, future, monitor in (
                ('odom', 'base_link', self.p('sensor_timeout'), self.p('odom_tf_future_tolerance'), self.pose_monitor),
                ('map', 'odom', 5., self.p('slam_tf_future_tolerance'), self.correction_monitor)):
            label = 'odom' if parent == 'odom' else 'slam'
            try:
                tf = self.buffer.lookup_transform(parent, child, Time())
                age = (ros_now-Time.from_msg(tf.header.stamp)).nanoseconds/1e9
                details[label+'_tf_age_s'] = age
                # SLAM Toolbox publishes scan timestamp + transform_timeout.
                # Permit only its bounded prediction horizon, independently of sensor stamps.
                if not -future-1e-9 <= age < limit:
                    reasons.append(label+'_tf_future' if age < -future else label+'_tf_timeout')
                    continue
                t = tf.transform.translation
                q = tf.transform.rotation
                if (not all(math.isfinite(v) for v in (t.x, t.y, t.z, q.x, q.y, q.z, q.w))
                        or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .05):
                    reasons.append(label+'_tf_invalid')
                    continue
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec*1e-9
                previous = monitor.previous
                continuous = monitor.observe((t.x, t.y, yaw), stamp)
                details.update({label+'_change_'+key: value for key, value in monitor.details.items()})
                if not continuous:
                    reason = label+'_'+getattr(monitor, 'reason', 'localization_jump')
                    reasons.append(reason)
                    if not self.estop and getattr(monitor, 'reason', 'jump') in ('jump', 'same_stamp_changed'):
                        self.estop = True
                        self.estop_reason = reason
                        # Preserve the triggering sample. Later healthy samples
                        # must not erase the evidence while the stop stays latched.
                        self.latched_fault = dict(
                            reason=reason, parent=parent, child=child,
                            ros_time_s=ros_now.nanoseconds*1e-9,
                            stamp_s=stamp, pose=[t.x, t.y, yaw],
                            previous_stamp_s=previous[1] if previous else None,
                            previous_pose=list(previous[0]) if previous else None,
                            change=dict(monitor.details))
            except TransformException:
                reasons.append(label+'_tf_missing')
        out = Twist()
        if not reasons:
            requested = (self.command.linear.x, self.command.linear.y, self.command.angular.z)
            v = safe_velocity(self.scan, requested, self.p('footprint_length'), self.p('footprint_width'),
                              self.p('clearance'), self.p('deceleration'), self.p('command_timeout')+.04,
                              (self.p('mount_x'), self.p('mount_y'), self.p('mount_yaw')))
            out.linear.x, out.linear.y, out.angular.z = v
            if any(requested) and not any(v):
                reasons.append('scan_collision_or_blind_sector')
        self.pub.publish(out)
        CommandGuard.report(self, reasons[0] if reasons else 'ready', details, now)


def main(args=None):
    rclpy.init(args=args)
    node = CommandGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
