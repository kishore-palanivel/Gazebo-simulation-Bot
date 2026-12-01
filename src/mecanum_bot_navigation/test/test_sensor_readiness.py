"""Exercise the actual mission readiness method without creating a DDS context."""
from types import SimpleNamespace as NS
from rclpy.time import Time
from rclpy.clock import ClockType
from mecanum_bot_navigation.autonomous_mission import Mission,ReadinessGate


def mission_fixture():
    parameters={'sensor_timeout':2.,'localization_failure_timeout':8.,'startup_timeout':90.}
    node=NS(map=NS(header=NS(frame_id='map')),
        scan=NS(header=NS(frame_id='base_link',stamp=Time(seconds=100.).to_msg()),
            ranges=[2.,float('inf')],range_min=.12,range_max=12.),
        scan_time=100.,map_time=100.,home=(0.,0.,0.),started=0.,
        sensor_gate=ReadinessGate(),reason='',stops=0,failures=[])
    node.p=lambda key:parameters[key]
    node.get_clock=lambda:NS(now=lambda:Time(seconds=100.,clock_type=ClockType.ROS_TIME))
    def stop():node.stops+=1
    node.stop=stop;node.fail=lambda reason:node.failures.append(reason)
    return node


def test_stale_scan_stamps_stop_and_eventually_report_error():
    node=mission_fixture();node.scan.header.stamp=Time(seconds=90.).to_msg()
    assert not Mission.sensors_ready(node,100.)
    assert node.stops==1 and not node.failures
    # Messages keep arriving, but their timestamps remain stale.
    node.scan_time=node.map_time=109.
    assert not Mission.sensors_ready(node,109.)
    assert node.failures and 'timestamp' in node.failures[-1]


def test_scan_recovers_before_deadline_and_resets_failure_gate():
    node=mission_fixture();node.scan.ranges=[float('nan')]
    assert not Mission.sensors_ready(node,100.)
    node.scan.ranges=[3.]
    assert Mission.sensors_ready(node,101.)
    assert node.sensor_gate.failed_since is None and not node.failures


def test_wrong_frames_fail_immediately():
    node=mission_fixture();node.scan.header.frame_id='unexpected_sensor_frame'
    assert not Mission.sensors_ready(node,100.)
    assert node.failures==['Unexpected map/laser frame']
