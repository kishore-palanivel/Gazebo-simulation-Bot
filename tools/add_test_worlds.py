"""Additional reproducible mazes; narrow clearance and unexpected obstruction."""
from pathlib import Path
import json,xml.etree.ElementTree as ET
from build_practice_arenas import build,ROOT
build('robot_narrow',3,51,2,door_width=.85)
path=build('robot_obstacles',4,31,5,door_width=1.)
tree=ET.parse(path);world=tree.getroot().find('world');model=ET.SubElement(world,'model',name='unexpected_obstacle');ET.SubElement(model,'static').text='true'
link=ET.SubElement(model,'link',name='block');ET.SubElement(link,'pose').text='3.1 3.1 .4 0 0 0'
for kind in ('visual','collision'):
 el=ET.SubElement(link,kind,name=kind);box=ET.SubElement(ET.SubElement(el,'geometry'),'box');ET.SubElement(box,'size').text='.35 .6 .8'
tree.write(path,encoding='unicode')
meta=json.loads(path.with_suffix('.json').read_text());meta['additional_obstacle']={'center':[3.1,3.1,.4],'size':[.35,.6,.8]};path.with_suffix('.json').write_text(json.dumps(meta,indent=2))
