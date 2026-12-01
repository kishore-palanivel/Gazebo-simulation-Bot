import math
from collections import deque
from types import SimpleNamespace as NS
from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
import pytest
from mecanum_bot_navigation.evaluation import aligned_point,Evaluator


@pytest.mark.parametrize('heading',[0.,math.pi/2,-math.pi/2,math.pi,.713])
def test_alignment_uses_home_heading_and_translation(heading):
    source=(2.,3.,heading);target=(-1.,.5,-.23)
    assert aligned_point(source[:2],source,target)==pytest.approx(target[:2])
    point=(2.+2*math.cos(heading),3.+2*math.sin(heading))
    assert aligned_point(point,source,target)==pytest.approx((-1.+2*math.cos(-.23),.5+2*math.sin(-.23)))


def test_home_matches_recording_time_instead_of_initial_truth():
    msg=PoseStamped();msg.header.stamp=Time(seconds=5.).to_msg()
    msg.pose.position.x=.2;msg.pose.orientation.w=1.
    node=NS(home=None,home_message=msg,truth_history=deque([(0.,(1.,1.,0.)),(4.98,(2.,3.,1.))]))
    Evaluator.align_home(node)
    assert node.home is None
    node.truth_history.append((5.001,(2.01,3.,1.)))
    Evaluator.align_home(node)
    assert node.home==(2.01,3.,1.) and node.map_home==(.2,0.,0.)
    assert node.alignment_error==pytest.approx(.001)
