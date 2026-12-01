"""Generate the simulator collision model from explicit simulation-only geometry."""
import math
import xml.etree.ElementTree as ET
from .mecanum import Geometry

def configured_model(template,config):
    Geometry(config['wheel_radius'],config['wheelbase'],config['track_width'],config['max_rpm'],config['polarity'])
    if not config.get('simulation_only'):raise ValueError('Expected simulation-only configuration')
    if not all(math.isfinite(config[k]) and config[k]>0 for k in ('footprint_length','footprint_width')):raise ValueError('Invalid footprint')
    if not 0<config['minimum_range']<config['maximum_range']:raise ValueError('Invalid sensor limits')
    if not all(math.isfinite(config[k]) for k in ('mount_x','mount_y','mount_z','mount_yaw')):raise ValueError('Invalid sensor mount')
    root=ET.parse(template).getroot();link=root.find('./model/link')
    for tag in ('collision','visual'):
        link.find(f'{tag}/geometry/box/size').text=f"{config['footprint_length']} {config['footprint_width']} .12"
    sensor=link.find("sensor[@type='ray']");sensor.find('pose').text=' '.join(str(v) for v in (config['mount_x'],config['mount_y'],config['mount_z'],0,0,config['mount_yaw']))
    sensor.find('ray/range/min').text=str(config['minimum_range']);sensor.find('ray/range/max').text=str(config['maximum_range'])
    return ET.tostring(root,encoding='unicode')
