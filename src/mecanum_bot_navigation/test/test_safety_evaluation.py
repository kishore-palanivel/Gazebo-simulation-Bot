import math
from pathlib import Path
from geometry_msgs.msg import Twist
from mecanum_bot_navigation.command_guard import command_is_fresh,sanitized_command
from mecanum_bot_navigation.evaluation import evaluation_grid
from mecanum_bot_navigation.navigation import shortest_tree


def test_command_expiry_sensor_loss_and_emergency_latch():
    assert command_is_fresh(10.1,10.,10.,.3,1.,False)
    assert not command_is_fresh(10.4,10.,10.3,.3,1.,False)
    assert not command_is_fresh(11.1,11.,10.,.3,1.,False)
    assert not command_is_fresh(10.1,10.,10.,.3,1.,True)


def test_invalid_commands_stop_and_finite_commands_are_bounded():
    msg=Twist();msg.linear.x=3.;msg.linear.y=4.;msg.linear.z=10.;msg.angular.z=8.
    limited=sanitized_command(msg,.5,.8)
    assert math.isclose(math.hypot(limited.linear.x,limited.linear.y),.5)
    assert limited.angular.z==.8 and limited.linear.z==0.
    msg.linear.x=math.nan
    stopped=sanitized_command(msg,.5,.8)
    assert stopped.linear.x==stopped.linear.y==stopped.angular.z==0.


def test_practice_arenas_have_connected_access_to_every_room():
    worlds=Path(__file__).resolve().parents[1]/'worlds'
    for name,count in [('airmouse_practice',5),('airmouse_loops',6),('airmouse_deadends',4)]:
        free,origin,res=evaluation_grid(worlds/(name+'.world'))
        cell=lambda x,y:(math.floor((y-origin[1])/res),math.floor((x-origin[0])/res))
        reachable=shortest_tree(free,cell(1.,1.))[0]
        assert all(cell((c+.5)*2.1,(r+.5)*2.1) in reachable for r in range(count) for c in range(count))


def test_model_is_compatible_with_gazebo_spawn_entity_unicode_parser():
    # spawn_entity.py reads the SDF as text and passes Unicode to lxml.
    # An encoding declaration produced by ElementTree.write breaks that interface.
    from lxml import etree
    model=Path(__file__).resolve().parents[1]/'config/robot.sdf'
    root=etree.fromstring(model.read_text())
    assert root.find('./model/link/sensor[@name="body_contacts"]') is not None
    assert root.find('./model/plugin/publish_odom_tf').text=='false'


def test_collision_roof_does_not_fill_flight_slice(tmp_path):
    world=tmp_path/'roof.world'
    world.write_text('''<sdf version="1.7"><world name="test"><model name="walls">
      <link name="wall"><pose>0 1 .5 0 0 0</pose><collision name="wall"><geometry><box><size>.1 2 1</size></box></geometry></collision></link>
      <link name="opposite"><pose>2 1 .5 0 0 0</pose><collision name="wall"><geometry><box><size>.1 2 1</size></box></geometry></collision></link>
      <link name="roof"><pose>1 1 2.4584 0 0 0</pose><collision name="roof"><geometry><box><size>2 2 .04</size></box></geometry></collision></link>
      </model></world></sdf>''')
    free,_,_=evaluation_grid(world,radius=0.)
    assert free.any(), 'Roof above the flight plane must not become a 2D obstacle'


def test_new_maze_rooms_and_external_home_are_connected():
    import json
    world=Path(__file__).resolve().parents[1]/'worlds/nidar_maze_v2.world'
    metadata=json.loads(world.with_suffix('.json').read_text())
    free,origin,res=evaluation_grid(world)
    cell=lambda p:(math.floor((p[1]-origin[1])/res),math.floor((p[0]-origin[0])/res))
    reachable=shortest_tree(free,cell(metadata['spawn']))[0]
    assert all(cell(room['center']) in reachable for room in metadata['rooms'])
