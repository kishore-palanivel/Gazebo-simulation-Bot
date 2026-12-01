#!/usr/bin/env python3
"""Build reproducible rulebook-informed practice worlds, not official replicas."""
import argparse
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('maze_generator',ROOT/'maze_gen/generate_maze_world.py')
generator=importlib.util.module_from_spec(spec);spec.loader.exec_module(generator)


def build(name,cells,seed,loops,door_width=1.2):
    output=ROOT/'src/mecanum_bot_navigation/worlds'/f'{name}.world'
    pitch=2.1
    maze=generator.Maze(cells,cells,seed);maze.generate();maze.add_extra_openings(loops)
    info=generator.build_world(maze,pitch,2.44,(0,0),(0,0),[],str(output))
    tree=ET.parse(output);world=tree.getroot().find('world');walls=world.find("model[@name='nidar_maze']")
    # Connected rooms have proper doorways instead of entire missing walls.
    index=0
    for (r,c),sides in maze.walls.items():
        if not sides['S'] and r<cells-1:
            y=(r+1)*pitch;cx=(c+.5)*pitch;length=(pitch-door_width)/2
            for sign in (-1,1):
                generator.add_box_link(walls,f'doorpost_{index}',cx+sign*(door_width+length)/2,y,1.22,length,.1,2.44,color='0.18 0.36 0.48 1');index+=1
        if not sides['E'] and c<cells-1:
            x=(c+1)*pitch;cy=(r+.5)*pitch;length=(pitch-door_width)/2
            for sign in (-1,1):
                generator.add_box_link(walls,f'doorpost_{index}',x,cy+sign*(door_width+length)/2,1.22,.1,length,2.44,color='0.18 0.36 0.48 1');index+=1
    # Self-contained ground and light, no Gazebo model database downloads.
    for include in list(world.findall('include')):world.remove(include)
    ground=ET.SubElement(world,'model',name='practice_floor');ET.SubElement(ground,'static').text='true'
    generator.add_box_link(ground,'floor',cells*pitch/2,cells*pitch/2,-.06,cells*pitch+.2,cells*pitch+.2,.1,color='0.12 0.15 0.19 1')
    light=ET.SubElement(world,'light',name='arena_light',type='directional')
    ET.SubElement(light,'pose').text='0 0 8 0 0 0';ET.SubElement(light,'diffuse').text='0.9 0.9 0.9 1'
    ET.SubElement(light,'direction').text='-0.3 -0.2 -1';ET.SubElement(light,'cast_shadows').text='true'
    scene=ET.SubElement(world,'scene');ET.SubElement(scene,'ambient').text='.55 .55 .55 1'
    # Exact 2-foot square launch marking (visual only), enclosing the model.
    pad=ET.SubElement(world,'model',name='launch_pad');ET.SubElement(pad,'static').text='true'
    link=ET.SubElement(pad,'link',name='pad');ET.SubElement(link,'pose').text='1 1 0.025 0 0 0'
    visual=ET.SubElement(link,'visual',name='launch_square');box=ET.SubElement(ET.SubElement(visual,'geometry'),'box')
    ET.SubElement(box,'size').text='.6096 .6096 .015'
    material=ET.SubElement(visual,'material');ET.SubElement(material,'ambient').text='.1 1 .3 1';ET.SubElement(material,'diffuse').text='.1 1 .3 1'
    # Simulator initial camera angle: entire arena with clear sight of launch.
    gui=ET.SubElement(world,'gui');camera=ET.SubElement(gui,'camera',name='overview')
    ET.SubElement(camera,'pose').text=f'{cells*pitch/2} {-cells*pitch*.6} {cells*pitch*1.15} 0 0.85 1.5708'
    tree.write(output,encoding='unicode',xml_declaration=True)
    metadata=dict(name=name,official_replica=False,source='https://www.nidar.org.in/NIDAR-26-27-Rulebook-Ver_2_2.pdf',
        seed=seed,cells=cells,room_clear_width_m=2.,door_clear_width_m=door_width,
        vertical_clearance_m=2.44,wall_thickness_m=.1,launch_size_m=.6096,
        physical_extent_m=cells*pitch+.1,loops_requested=loops,spawn=[1.,1.,.5],**info)
    output.with_suffix('.json').write_text(json.dumps(metadata,indent=2))
    return output


if __name__=='__main__':
    for args in [('airmouse_practice',5,27,5),('airmouse_deadends',4,17,0),('airmouse_loops',6,42,10)]:
        print(build(*args))
