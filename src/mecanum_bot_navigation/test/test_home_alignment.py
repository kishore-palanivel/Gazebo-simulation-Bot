import math
import numpy as np
from mecanum_bot_navigation.home_alignment import HomeAlignment,scan_points


def room_scan(pose, seed=0):
    # Enclosing room with an asymmetric opening and nearby corridor surfaces.
    walls=[((-1,-1),(1,-1)),((-1,-1),(-1,1)),((-1,1),(1,1)),
           ((1,-1),(1,-.6)),((1,.6),(1,1)),((1,-.6),(3,-.6)),
           ((1,.6),(3,.6)),((3,-.6),(3,.6))]
    angles=np.linspace(-math.pi,math.pi,360)
    directions=np.column_stack((np.cos(angles+pose[2]),np.sin(angles+pose[2])))
    ranges=np.full(360,np.inf)
    cross=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
    for a,b in walls:
        a,b=np.array(a),np.array(b);v=b-a;offset=a-np.array(pose[:2])
        det=cross(directions,v)
        with np.errstate(divide='ignore',invalid='ignore'):
            t=cross(offset,v)/det;u=cross(offset,directions)/det
        valid=(t>0)&(u>=0)&(u<=1)
        ranges[valid]=np.minimum(ranges[valid],t[valid])
    rng=np.random.default_rng(seed);ranges+=rng.normal(0,.01,len(ranges))
    return scan_points(ranges,-math.pi,2*math.pi/359)


def test_home_scan_corrects_drift_and_rotation_with_noise():
    reference=HomeAlignment(room_scan((0,0,0)))
    for truth in ((.38,-.25,.08),(-.3,.22,-.1),(.1,.1,math.pi-.04)):
        # SLAM may be wrong by nearly half a metre after a full mission.
        estimate=reference.locate(room_scan(truth,1),(0.,0.,truth[2]-.05))
        assert estimate is not None
        pose,rms,overlap=estimate
        assert math.dist(pose[:2],truth[:2])<.025
        assert abs(math.atan2(math.sin(pose[2]-truth[2]),math.cos(pose[2]-truth[2])))<.02
        assert rms<.02 and overlap>.7


def test_home_alignment_rejects_unobservable_corridor_and_missing_data():
    y=np.linspace(-3,3,100)
    points=np.concatenate((np.column_stack((np.full(100,-1.),y)),
                           np.column_stack((np.full(100,1.),y))))
    matcher=HomeAlignment(points)
    assert matcher.locate(points,(0,0,0)) is None
    assert matcher.locate(np.empty((0,2)),(0,0,0)) is None
    assert matcher.locate(points,(math.nan,0,0)) is None


def docking_fixture(relative=(.3,-.2,.1), clear=True):
    from types import SimpleNamespace as NS
    scan=NS(ranges=[math.inf]*360,angle_min=-math.pi,
            angle_increment=2*math.pi/359,range_min=.12)
    node=NS(docking=True,dock_started=0.,dock_pose=relative,
        dock_valid_since=None,dock_invalid_since=None,dock_scan=scan,
        scan=scan,dock_fit=(relative,.01,.9),pose=(0.,0.,0.),
        home=(0.,0.,0.),previous_world=(0.,0.),dt=.05,
        completion_reason='Frontiers exhausted',failures=[],commands=[],events=[],saves=0)
    parameters={'localization_failure_timeout':8.,'acceleration':.6,
                'robot_radius':.25,'safety_margin':.1}
    node.p=lambda k:parameters[k]
    node.clear=lambda a,b:clear
    def stop():
        node.previous_world=(0.,0.);node.commands.append((0.,0.,0.))
    node.stop=stop;node.fail=lambda reason:node.failures.append(reason)
    node.transition=lambda event:node.events.append(event)
    def save():node.saves+=1
    node.save=save
    node.cmd=NS(publish=lambda cmd:node.commands.append((cmd.linear.x,cmd.linear.y,cmd.angular.z)))
    return node


def test_docking_requires_valid_stable_scan_arrival():
    from mecanum_bot_navigation.autonomous_mission import Mission
    node=docking_fixture((.03,.01,.02))
    Mission.dock(node,1.)
    assert not node.events
    Mission.dock(node,2.1)
    assert node.events==['home'] and node.saves==1
    node=docking_fixture((.01,0.,0.));node.dock_fit=None
    Mission.dock(node,1.);Mission.dock(node,10.)
    assert not node.events and node.failures
    assert all(cmd==(0.,0.,0.) for cmd in node.commands)


def test_docking_preserves_map_and_live_scan_stops():
    from mecanum_bot_navigation.autonomous_mission import Mission
    node=docking_fixture(clear=False)
    Mission.dock(node,1.)
    assert node.commands[-1]==(0.,0.,0.)
    node=docking_fixture((.3,0.,0.))
    # Obstacle behind the robot blocks the requested backward docking motion.
    node.scan.ranges[0]=.25
    Mission.dock(node,1.)
    assert node.commands[-1][:2]==(0.,0.)
    node=docking_fixture((.3,0.,0.))
    Mission.dock(node,1.)
    assert -.12<=node.commands[-1][0]<0. and node.commands[-1][1]==0.
