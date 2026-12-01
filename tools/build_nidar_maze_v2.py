#!/usr/bin/env python3
"""Independent modular practice maze. Geometry is never a navigation input."""
import json,math,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.ndimage import label,distance_transform_edt
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'src/mecanum_bot_navigation/worlds/nidar_maze_v2.world'
EVIDENCE=ROOT/'validation/maze_v2'
HEIGHT=2.4384;THICKNESS=.1;WIDTH=1.2
SPAWN=(1.,1.9,.5)
SOURCE='https://www.nidar.org.in/NIDAR-26-27-Rulebook-Ver_2_2.pdf'


def box_link(model,name,rect,z,height,color='0.55 0.66 0.72 1',collision=True):
    x0,y0,x1,y1=rect
    link=ET.SubElement(model,'link',name=name)
    ET.SubElement(link,'pose').text=f'{(x0+x1)/2:.6f} {(y0+y1)/2:.6f} {z:.6f} 0 0 0'
    for tag in (('collision','visual') if collision else ('visual',)):
        child=ET.SubElement(link,tag,name=name+'_'+tag)
        geometry=ET.SubElement(child,'geometry');shape=ET.SubElement(geometry,'box')
        ET.SubElement(shape,'size').text=f'{x1-x0:.6f} {y1-y0:.6f} {height:.6f}'
        if tag=='visual':
            material=ET.SubElement(child,'material')
            ET.SubElement(material,'ambient').text=color;ET.SubElement(material,'diffuse').text=color
    return link


def model(world,name):
    result=ET.SubElement(world,'model',name=name);ET.SubElement(result,'static').text='true'
    return result


def contains(rects,x,y):
    result=np.zeros(np.broadcast(x,y).shape,dtype=bool)
    for x0,y0,x1,y1 in rects:result|=(x>=x0)&(x<x1)&(y>=y0)&(y<y1)
    return result


def wall_boxes(free_rects):
    # Exact coordinate-compressed Boolean shell, outside the requested clear space.
    # Compression uses every rectangle edge and its 0.1 m outward offset.
    expanded=[(a-THICKNESS,b-THICKNESS,c+THICKNESS,d+THICKNESS) for a,b,c,d in free_rects]
    xs=sorted(set(round(v,6) for r in free_rects+expanded for v in (r[0],r[2])))
    ys=sorted(set(round(v,6) for r in free_rects+expanded for v in (r[1],r[3])))
    xx=(np.array(xs[:-1])+xs[1:])/2;yy=(np.array(ys[:-1])+ys[1:])/2
    shell=contains(expanded,xx[None,:],yy[:,None])&~contains(free_rects,xx[None,:],yy[:,None])
    rectangles=[];active={}
    for row,occupied in enumerate(shell):
        runs=[];i=0
        while i<len(occupied):
            if not occupied[i]:i+=1;continue
            start=i
            while i<len(occupied) and occupied[i]:i+=1
            runs.append((start,i))
        updated={}
        for run in runs:
            start=active.pop(run,row);updated[run]=start
        for (a,b),start in active.items():rectangles.append((xs[a],ys[start],xs[b],ys[row]))
        active=updated
    for (a,b),start in active.items():rectangles.append((xs[a],ys[start],xs[b],ys[-1]))
    return rectangles


def build():
    EVIDENCE.mkdir(parents=True,exist_ok=True)
    corridors=[];edges=[]
    def hall(a,b,kind='corridor'):
        x0,y0=a;x1,y1=b;assert x0==x1 or y0==y1
        r=(min(x0,x1)-WIDTH/2,min(y0,y1)-WIDTH/2,max(x0,x1)+WIDTH/2,max(y0,y1)+WIDTH/2)
        corridors.append(dict(a=a,b=b,rect=r,width_m=WIDTH,kind=kind))
        if kind=='corridor':edges.append((a,b))
    # New graph: three long rows, asymmetric vertical links, four independent cycles.
    for y,count in [(3,3),(7,2),(11,3)]:
        for i in range(count):hall((1+4*i,y),(5+4*i,y))
    for x,levels in [(1,(3,7)),(5,(3,7)),(9,(3,7)),(13,(3,))]:
        for y in levels:hall((x,y),(x,y+4))
    hall(SPAWN[:2],(1,3),'entry')
    rooms=[]
    for x,y,doors in [(3,5,('S','N')),(7,5,('S','N')),(11,5,('S',)),
                      (3,9,('W','E')),(7,9,('S','N')),(11,9,('N',))]:
        rooms.append(dict(name=f'room_{len(rooms)+1}',center=(x,y),rect=(x-1,y-1,x+1,y+1),clear_size_m=[2.,2.],doors=doors))
        for side in doors:
            if side=='S':hall((x,y-2),(x,y-1),'room_door')
            if side=='N':hall((x,y+1),(x,y+2),'room_door')
            if side=='W':hall((x-2,y),(x-1,y),'room_door')
            if side=='E':hall((x+1,y),(x+2,y),'room_door')
    chamber=(1.6,12.,4.4,14.8)
    hall((3,11),(3,12.6),'chamber_door')
    free_rects=[c['rect'] for c in corridors]+[r['rect'] for r in rooms]+[chamber]
    walls=wall_boxes(free_rects)
    obstacles=[(2.8,13.2,3.2,13.6)]
    sdf=ET.Element('sdf',version='1.7');world=ET.SubElement(sdf,'world',name='nidar_maze_v2')
    physics=ET.SubElement(world,'physics',name='realtime',type='ode')
    for tag,val in [('max_step_size','.004'),('real_time_update_rate','250'),('real_time_factor','1')]:ET.SubElement(physics,tag).text=val
    ET.SubElement(world,'gravity').text='0 0 -9.8'
    structure=model(world,'nidar_v2_walls')
    for i,rect in enumerate(walls):box_link(structure,f'wall_{i}',rect,HEIGHT/2,HEIGHT)
    obstacle_model=model(world,'structural_obstacles')
    for i,rect in enumerate(obstacles):box_link(obstacle_model,f'obstacle_{i}',rect,.6,1.2,'0.8 0.4 0.1 1')
    floor=model(world,'floor');box_link(floor,'floor',(0,0,14,15),-.05,.1,'0.12 0.15 0.19 1')
    # Closed collision cap touches all wall tops, preventing over-wall escape.
    roof=model(world,'netted_roof');cap=box_link(roof,'collision_cap',(0,0,14,15),HEIGHT+.02,.04,'0.25 0.35 0.4 .08')
    ET.SubElement(cap.find('visual'),'transparency').text='.94'
    for axis,count in [('x',70),('y',75)]:
        for i in range(count+1):
            t=i*.2
            rect=(max(0,t-.004),0,min(14,t+.004),15) if axis=='x' else (0,max(0,t-.004),14,min(15,t+.004))
            # Net is visual; the complete collision cap above is the containment surface.
            box_link(roof,f'net_{axis}_{i}',rect,HEIGHT+.045,.008,'0.35 0.55 0.6 .22',False)
    pad=model(world,'external_launch_landing')
    x,y=SPAWN[:2];box_link(pad,'two_foot_pad',(x-.3048,y-.3048,x+.3048,y+.3048),.006,.008,'0.1 .85 .25 1',False)
    # Modular reference lines are visual markings, never obstacles.
    grid=model(world,'one_metre_reference_grid')
    for x in range(15):box_link(grid,f'grid_x_{x}',(max(0,x-.004),0,min(14,x+.004),15),.001,.001,'.28 .34 .4 1',False)
    for y in range(16):box_link(grid,f'grid_y_{y}',(0,max(0,y-.004),14,min(15,y+.004)),.001,.001,'.28 .34 .4 1',False)
    light=ET.SubElement(world,'light',name='arena_light',type='directional')
    ET.SubElement(light,'pose').text='7 7 10 0 0 0';ET.SubElement(light,'diffuse').text='.9 .9 .9 1'
    ET.SubElement(light,'direction').text='-.3 -.2 -1'
    scene=ET.SubElement(world,'scene');ET.SubElement(scene,'ambient').text='.65 .65 .65 1'
    gui=ET.SubElement(world,'gui');camera=ET.SubElement(gui,'camera',name='v2_overview')
    ET.SubElement(camera,'pose').text='7 -5 18 0 .95 1.5708'
    ET.indent(sdf);ET.ElementTree(sdf).write(OUT,encoding='unicode',xml_declaration=True)
    metadata=dict(name='nidar_maze_v2',official_replica=False,source=SOURCE,
        source_sections=['8.21–8.24','Annexure 2: Arena, Grid & Mission Environment','Annexure 5: reference arena'],
        grid_spacing_m=1.,floor_extent_m=[14.,15.],wall_thickness_m=THICKNESS,vertical_clearance_m=HEIGHT,
        corridor_clear_width_m=WIDTH,launch_size_m=[.6096,.6096],spawn=list(SPAWN),
        common_portal=dict(y=2.4,x_min=.4,x_max=1.6,clear_width_m=1.2),
        corridors=corridors,rooms=rooms,chamber_rect=chamber,obstacles=obstacles,walls=walls,
        intended_free_rectangles=free_rects,
        notes=['Reference grid is 1 m; wall faces include explicit thickness offsets.',
               'Corridors are uniformly 1.2 m clear. Rooms and obstacle chamber widen locally.',
               'External launch bay is contained and roofed, connected to the maze at one portal.',
               'Unoccupied construction voids are sealed, not intended navigation areas.'])
    OUT.with_suffix('.json').write_text(json.dumps(metadata,indent=2)+'\n')
    verify(metadata)
    draw(metadata)
    print(OUT)


def verify(metadata):
    # Independently read actual SDF collision rectangles at the flight slice.
    tree=ET.parse(OUT);boxes=[];roofs=[];floor=[];all_bounds=[]
    for link in tree.getroot().findall('./world/model/link'):
        pose=list(map(float,link.findtext('pose').split()))
        for geometry in link.findall('visual/geometry/box'):
            sx,sy,sz=map(float,geometry.findtext('size').split())
            all_bounds.append((pose[0]-sx/2,pose[1]-sy/2,pose[0]+sx/2,pose[1]+sy/2))
        for collision in link.findall('collision'):
            sx,sy,sz=map(float,collision.findtext('geometry/box/size').split())
            r=(pose[0]-sx/2,pose[1]-sy/2,pose[0]+sx/2,pose[1]+sy/2)
            if pose[2]-sz/2<=.5<=pose[2]+sz/2:boxes.append(r)
            if link.attrib['name']=='collision_cap':roofs.append((r,pose[2]-sz/2))
            if link.attrib['name']=='floor':floor.append((r,pose[2]+sz/2))
    bounds=(min(b[0] for b in all_bounds),min(b[1] for b in all_bounds),max(b[2] for b in all_bounds),max(b[3] for b in all_bounds))
    assert bounds[2]-bounds[0]<=15.+1e-6 and bounds[3]-bounds[1]<=15.+1e-6
    assert all(min(c-a,d-b)<=THICKNESS+1e-6 for a,b,c,d in metadata['walls'])
    resolution=.02;xx=(np.arange(700)+.5)*resolution;yy=(np.arange(750)+.5)*resolution
    intended=contains(metadata['intended_free_rectangles'],xx[None,:],yy[:,None])
    blocked=contains(boxes,xx[None,:],yy[:,None]);free=~blocked
    labels,_=label(free);cell=lambda p:(int(p[1]/resolution),int(p[0]/resolution))
    home_label=labels[cell(SPAWN)]
    intended_navigable=intended&~contains(metadata['obstacles'],xx[None,:],yy[:,None])
    assert home_label and np.all(labels[intended_navigable]==home_label),'Disconnected intended free space'
    assert np.all(free[intended_navigable]),'Walls encroach on clear navigation rectangles'
    assert np.count_nonzero((labels==home_label)&~intended)==0,'Escape into construction void or outside arena'
    # Validate a 0.35 m centre keepout with conservative raster half-cell allowance.
    clearance=distance_transform_edt(free)*resolution-resolution*math.sqrt(2)/2
    safe=free&(clearance>=.35)
    components,_=label(safe);home_component=components[cell(SPAWN)]
    targets=[SPAWN[:2]]+[r['center'] for r in metadata['rooms']]
    for hall in metadata['corridors']:
        a,b=hall['a'],hall['b']
        targets.extend([(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t) for t in np.linspace(0,1,9)])
    targets.extend([(2.,13.4),(4.,13.4),(3.,12.3),(3.,14.3)])
    assert home_component and all(components[cell(p)]==home_component for p in targets),'Footprint-disconnected intended route'
    # Whole room rectangles must remain 2 x 2 clear, with no obstacle intrusion.
    for room in metadata['rooms']:
        x0,y0,x1,y1=room['rect'];assert math.isclose(x1-x0,2.) and math.isclose(y1-y0,2.)
        mask=contains([room['rect']],xx[None,:],yy[:,None]);assert not np.any(blocked&mask)
    assert len(roofs)==1 and math.isclose(roofs[0][1],HEIGHT,abs_tol=1e-6)
    assert math.isclose(floor[0][1],0.,abs_tol=1e-6)
    # Portal at y=2.4 is the sole neck between the outside launch bay and main maze.
    row=int((2.4-resolution/2)/resolution)
    accessible=xx[labels[row]==home_label]
    assert accessible.min()>=.4-1e-6 and accessible.max()<=1.6+1e-6
    # Graph topology of main corridor network; room shortcuts add further alternatives.
    degrees={}
    for hall in metadata['corridors']:
        if hall['kind']!='corridor':continue
        for p in (hall['a'],hall['b']):degrees[tuple(p)]=degrees.get(tuple(p),0)+1
    edge_count=sum(degrees.values())//2;nodes=len(degrees)
    report=dict(passed=True,source=SOURCE,checks_from='Actual SDF collision geometry; 0.02 m flight-slice raster plus analytic rectangle dimensions',
        overall_floor_extent_m=[14.,15.],all_geometry_bounds_m=bounds,all_geometry_within_15m_square=True,maximum_allowed_m=[15.,15.],reference_grid_m=1.,
        uniform_corridor_clear_width_m=1.2,wall_thickness_m=.1,
        corridor_centre_pitch_m=4.,room_count=len(metadata['rooms']),room_clear_sizes_m=[r['clear_size_m'] for r in metadata['rooms']],
        roof_underside_m=roofs[0][1],floor_top_m=floor[0][1],vertical_clearance_m=HEIGHT,
        launch_square_m=[.6096,.6096],launch_centre_m=list(SPAWN[:2]),launch_pad_to_entry_gap_m=2.4-(SPAWN[1]+.3048),
        common_entry_exit_count=1,portal_clear_width_m=1.2,
        main_graph_nodes=nodes,main_graph_edges=edge_count,main_graph_independent_cycles=edge_count-nodes+1,
        main_graph_dead_ends=sum(d==1 for d in degrees.values()),T_junctions=sum(d==3 for d in degrees.values()),four_way_intersections=sum(d==4 for d in degrees.values()),
        additional_single_door_room_dead_ends=2,longest_straight_corridor_m=12.,
        obstacle_bypass_clear_width_m=(2.8-.4)/2,
        all_intended_free_space_connected=True,no_horizontal_escape=True,
        all_room_and_corridor_samples_reachable_at_035m_keepout=True,keepout_samples=len(targets),
        roof_collision_present=True,walls_meet_roof=True,wall_box_count=len(metadata['walls']),
        world_sha256=hashlib.sha256(OUT.read_bytes()).hexdigest())
    assert edge_count-nodes+1>=2 and report['main_graph_dead_ends']>=2
    assert report['T_junctions']>=1 and report['four_way_intersections']>=1
    assert report['obstacle_bypass_clear_width_m']>=1.
    assert report['launch_pad_to_entry_gap_m']>0
    (EVIDENCE/'dimensions.json').write_text(json.dumps(report,indent=2)+'\n')


def draw(metadata):
    fig,ax=plt.subplots(figsize=(12,12))
    ax.set_facecolor('#e6e9ec')
    for a,b,c,d in metadata['intended_free_rectangles']:ax.add_patch(Rectangle((a,b),c-a,d-b,fc='white',ec='none'))
    for a,b,c,d in metadata['walls']:ax.add_patch(Rectangle((a,b),c-a,d-b,fc='#334858'))
    for a,b,c,d in metadata['obstacles']:ax.add_patch(Rectangle((a,b),c-a,d-b,fc='#df8b30'))
    for room in metadata['rooms']:
        x,y=room['center'];ax.text(x,y,room['name'].replace('_',' ').upper()+'\n2.00 × 2.00 m',ha='center',va='center',fontsize=8)
    x,y=SPAWN[:2];ax.add_patch(Rectangle((x-.3048,y-.3048),.6096,.6096,fc='#37a66a'))
    ax.annotate('External launch / HOME\n0.6096 × 0.6096 m',(x,y),(3,.6),arrowprops={'arrowstyle':'->'},fontsize=9)
    ax.annotate('Single entry / exit\n1.20 m clear',(1,2.4),(3.4,1.8),arrowprops={'arrowstyle':'->'},fontsize=9)
    ax.text(3,13.4,'0.40 m\nobstacle',ha='center',va='center',fontsize=8)
    ax.annotate('1.20 m bypass',(2.1,13.4),(0,14.5),arrowprops={'arrowstyle':'->'},fontsize=8)
    ax.annotate('',(13.6,3),(13.6,7),arrowprops={'arrowstyle':'<->'});ax.text(13.8,5,'4.00 m grid pitch',rotation=90,va='center',fontsize=8)
    ax.annotate('',(1,3.1),(13,3.1),arrowprops={'arrowstyle':'<->','color':'#8a45a0'});ax.text(7,2.75,'12.00 m straight corridor · 1.20 m clear',ha='center',fontsize=9,color='#8a45a0')
    ax.annotate('',(-.65,0),(-.65,15),arrowprops={'arrowstyle':'<->'});ax.text(-.85,7.5,'15.00 m overall',rotation=90,ha='center',va='center')
    ax.annotate('',(0,-.6),(14,-.6),arrowprops={'arrowstyle':'<->'});ax.text(7,-.85,'14.00 m overall',ha='center')
    ax.set(xlim=(-1.2,15),ylim=(-1.2,16),xticks=range(15),yticks=range(16),xlabel='x (m) · 1 m reference grid',ylabel='y (m)')
    ax.grid(alpha=.2,lw=.5);ax.set_aspect('equal')
    ax.set_title('NIDAR maze v2 — new practice layout, not an official replica\n0.10 m walls outside clear space · 2.4384 m to collision roof underside',fontsize=12)
    fig.text(.5,.015,'Six 2 m rooms · four main graph cycles · dead ends · T and four-way junctions · closed netted collision roof\nGrey voids are sealed construction space. Roof omitted from this dimensioned top view.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.05,1,1));fig.savefig(EVIDENCE/'top_view.png',dpi=180);fig.savefig(EVIDENCE/'top_view.pdf');plt.close(fig)


if __name__=='__main__':build()
