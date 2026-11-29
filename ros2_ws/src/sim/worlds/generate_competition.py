#!/usr/bin/env python3
"""Generate a provisional competition layout from the user-supplied track sketch.

Coordinates are hand-authored in the sketch's 1600 x 1065 image frame, then
converted to metres (x right, y up). No source image or external assets are
required. Run from any directory: python3 generate_competition.py
Use --preview /tmp/competition.png for an optional Pillow overhead rendering.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

SCALE = 0.0173
ORIGIN = (5, 1052)
LINE_WIDTH = 0.035
SPAWN_PX = (974, 914)
SPAWN_YAW = -0.35
RAMP_HEIGHT = 0.08
# First pair is the start; subsequent pairs are straight endpoints and six-value
# tuples are cubic Bezier control points + endpoint. Broken boundaries at road
# junctions are intentional: no artificial lane is painted through intersections.
BORDERS = [
    [(495,110),(110,110),(55,110,14,150,14,204),(14,963),
     (14,1018,54,1052,108,1052),(460,1052),(499,1052,513,1007,551,1007),
     (1250,1007),(1306,1007,1336,975,1336,925),(1336,819),
     (1336,774,1303,741,1250,741),(1218,741,1198,722,1198,686),
     (1198,552),(1198,523,1242,477,1242,446),(1242,310)],
    [(495,167),(110,167),(88,167,70,183,70,207),(70,240),
     (70,263,83,277,104,277),(145,277),(222,244,279,259,328,292),
     (379,326,411,379,411,455),(411,483,424,517,450,517),(489,517),
     (526,517,556,546,556,582),(556,690),(556,724,568,741,591,741),
     (1130,741),(1154,741,1168,722,1168,692),(1168,553),
     (1168,516,1213,478,1213,445),(1213,320),(1213,294,1194,275,1168,275),
     (1105,275)],
    [(495,139),(610,139),(722,134,758,164,839,208),
     (921,254,971,247,1057,247),(1172,247)],
    [(495,110),(544,75),(615,75),(722,69,784,111,853,150),
     (932,196,982,182,1057,182),(1105,218),(1169,218),
     (1191,218,1213,190,1213,166),(1213,107),
     (1213,53,1254,14,1308,14),(1499,14),(1550,14,1587,51,1587,108)],
    [(495,167),(544,203),(615,203),(713,190,755,222,826,263),
     (908,310,973,310,1057,310),(1105,275)],
    [(1245,166),(1245,106),(1245,71,1275,42,1308,42),(1325,42)],
    [(1271,166),(1271,109),(1271,88,1286,71,1307,71),(1499,71),
     (1517,71,1530,88,1530,108)],
    [(1271,166),(1271,193,1293,218,1322,218),(1499,218),
     (1517,218,1530,203,1530,185)],
    [(1242,310),(1242,285,1267,275,1298,275),(1499,275),
     (1550,275,1587,235,1587,181)],
    [(104,334),(145,334),(212,304,261,319,299,347),
     (337,376,355,411,355,455),(355,489,340,517,312,517),(104,517),
     (83,517,70,502,70,479),(70,360)],
    [(132,277),(132,306),(145,306)],
    [(14,251),(42,251),(42,210),(42,170,71,139,110,139),(495,139)],
    [(14,492),(42,492),(42,360),(70,360)],
    [(14,714),(42,714),(42,600),(70,600)],
    [(14,963),(42,963),(42,823),(70,823)],
    # Four city blocks and their unmarked junction approaches.
    [(110,575),(140,575),(162,575,180,591,180,615),(180,701),
     (180,723,164,741,140,741),(110,741),(87,741,70,724,70,702),
     (70,615),(70,592,87,575,110,575)],
    [(278,575),(315,575),(338,575,355,591,355,615),(355,701),
     (355,723,338,741,315,741),(278,741),(255,741,238,724,238,702),
     (238,615),(238,592,255,575,278,575)],
    [(110,798),(140,798),(162,798,180,814,180,838),(180,954),
     (180,977,164,995,140,995),(110,995),(87,995,70,978,70,955),
     (70,838),(70,815,87,798,110,798)],
    [(278,798),(315,798),(338,798,355,814,355,838),(355,954),
     (355,977,338,995,315,995),(278,995),(255,995,238,978,238,955),
     (238,838),(238,815,255,798,278,798)],
    [(97,517),(97,546),(154,546),(154,575)],
    [(264,517),(264,546),(329,546),(329,575)],
    [(180,715),(209,715),(209,600),(238,600)],
    [(355,715),(383,715),(383,600),(411,600)],
    [(97,741),(97,770),(154,770),(154,798)],
    [(264,741),(264,770),(329,770),(329,798)],
    [(180,969),(209,969),(209,823),(238,823)],
    [(355,969),(383,969),(383,823),(411,823)],
    [(97,995),(97,1023),(154,1023),(154,1052)],
    [(264,995),(264,1023),(329,1023),(329,1052)],
    # Narrow street beside the city and slip lane with interrupted marking.
    [(411,546),(450,546),(498,546,527,557,527,584),(527,618),
     (498,665),(498,702),(450,741),(411,741),(411,546)],
    [(411,769),(450,769),(479,769,498,790,498,819),(498,982),
     (498,1009,480,1023,450,1023),(411,1023),(411,769)],
    # Bus corridor, parking and starting spur.
    [(498,794),(527,794),(527,979),(698,979),(698,950),(1002,950),
     (1002,979),(1073,979),(1007,920,986,893,952,893),(888,893),(888,921),
     (952,921),(980,921,1020,958,1041,979),(1169,979),(1169,799)],
    [(698,1007),(698,1036),(1002,1036),(1002,1007)],
    [(551,769),(1169,769)],
    [(527,798),(1169,798)],
    [(1198,813),(1198,947),(1198,967,1209,979,1228,979),(1276,979),
     (1296,979,1308,965,1308,943),(1308,820),
     (1308,791,1285,769,1250,769),(1228,769),
     (1209,769,1198,786,1198,813)],
]
DASHES = [
    [(544,107),(615,107),(719,101,773,136,840,177),
     (922,222,978,216,1057,216)],
    [(544,171),(615,171),(714,161,766,196,835,239),
     (913,283,976,279,1057,279)],
    [(1325,42),(1492,42)], [(1377,247),(1492,247)],
    [(1242,327),(1242,445),(1242,478,1198,519,1198,553),(1198,714)],
    [(527,618),(527,741)],
    [(702,979),(1112,979)], [(702,1007),(1002,1007)],
    [(145,306),(220,277,276,287,318,324),(360,361,383,403,383,455)],
]
CROSSWALKS = [
    (97,279,132,334), (355,458,411,489), (699,741,731,798),
    (1170,836,1198,870), (1309,851,1335,881), (635,980,668,1006),
]
FEATURES = {
    'start': (900,906), 'parking': (850,1024), 'bus_lane': (850,784),
    'traffic_light_intersection': (209,770), 'random_start_area': (210,530),
    'ramp': (320,139), 'speed_curve_tunnel': (333,353),
    'highway': (810,177), 'roundabout': (1242,247),
    'variable_lane_width': (1242,135), 'missing_markings': (1557,145),
}


def point(p):
    return ((p[0]-ORIGIN[0])*SCALE, (ORIGIN[1]-p[1])*SCALE)


def elevation(x, y):
    if 108 <= y <= 169 and 200 <= x <= 440:
        return RAMP_HEIGHT * min(1, (x-200)/80, (440-x)/80)
    return 0.0


def trace(commands):
    points = [commands[0]]
    for command in commands[1:]:
        x, y = points[-1]
        if len(command) == 2:
            # Subdivide straight lines too, so ramp markings follow the surface.
            n = max(1, math.ceil(math.dist((x,y), command)/4))
            points.extend([(x+(command[0]-x)*i/n, y+(command[1]-y)*i/n)
                           for i in range(1,n+1)])
        else:
            a,b,c,d,e,f = command
            n = max(8, math.ceil((math.dist((x,y),(a,b)) +
                                 math.dist((a,b),(c,d)) + math.dist((c,d),(e,f)))/4))
            for i in range(1,n+1):
                t = i/n
                u = 1-t
                points.append((u**3*x+3*u*u*t*a+3*u*t*t*c+t**3*e,
                               u**3*y+3*u*u*t*b+3*u*t*t*d+t**3*f))
    return points


class Paint:
    def __init__(self):
        self.quads = []

    def rectangle(self, x0,y0,x1,y1):
        self.quads.append([(x0,y0),(x1,y0),(x1,y1),(x0,y1)])

    def stroke(self, commands, width=LINE_WIDTH/SCALE, dashed=False):
        elapsed = 0.0
        for a,b in zip((points := trace(commands)), points[1:]):
            length = math.dist(a,b)
            if length < 1e-9:
                continue
            # Cut at exact dash boundaries, independent of curve tessellation.
            offset = 0.0
            while offset < length-1e-9:
                step = min(length-offset, 7-(elapsed % 7)) if dashed else length-offset
                if not dashed or int(elapsed//7) % 2 == 0:
                    dx,dy = (b[0]-a[0])/length, (b[1]-a[1])/length
                    x,y = a[0]+dx*offset, a[1]+dy*offset
                    nx,ny = -dy*width/2, dx*width/2
                    self.quads.append([(x+nx,y+ny),(x+dx*step+nx,y+dy*step+ny),
                                       (x+dx*step-nx,y+dy*step-ny),(x-nx,y-ny)])
                offset += step
                elapsed += step
                if dashed and abs(elapsed/7-round(elapsed/7)) < 1e-8:
                    elapsed = round(elapsed/7)*7


def painting():
    white,red = Paint(),Paint()
    for border in BORDERS:
        white.stroke(border)
    for dash in DASHES:
        white.stroke(dash, dashed=True)
    # Central island and the deliberately open east side of the upper loop.
    white.stroke([(1242+36*math.cos(i*math.tau/96),247+36*math.sin(i*math.tau/96))
                  for i in range(97)])
    for x0,y0,x1,y1 in CROSSWALKS:
        if x1-x0 > y1-y0:
            for x in range(x0,x1,5):
                white.rectangle(x,y0,min(x+2,x1),y1)
        else:
            for y in range(y0,y1,5):
                white.rectangle(x0,y,x1,min(y+2,y1))
    for x in range(759,1002,61):
        white.stroke([(x,950),(x,979)])
        white.stroke([(x,1007),(x,1036)])
    # Start box and checkered line are behind the spawn's forward camera view.
    white.stroke([(920,899),(893,899),(893,915),(920,915)])
    for x in range(935,959,4):
        for y in range(894,921,4):
            if (x//4+y//4)%2 == 0:
                white.rectangle(x,y,x+4,min(y+4,921))
    red.rectangle(528,771,695,796)
    red.rectangle(733,771,1167,796)
    # Leave checkered paint behind the car rather than underneath its lane fit.
    return white,red


def text(parent, tag, value):
    node = ET.SubElement(parent,tag)
    node.text = str(value)
    return node


def numbers(values):
    return ' '.join(f'{v:.8f}' for v in values)


def mesh_xml(paint, color='1 1 1 1'):
    """COLLADA triangle mesh, z up, with all triangle normals facing up."""
    vertices = []
    for quad in paint.quads:
        converted = [(*point(p), elevation(*p)+.003) for p in quad]
        # Strokes and rectangles have opposite winding in image coordinates.
        a,b,c = converted[:3]
        cross = (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        order = (0,1,2,0,2,3) if cross > 0 else (0,2,1,0,3,2)
        for index in order:
            vertices.extend(converted[index])
    n = len(vertices)//3
    root = ET.Element('COLLADA',xmlns='http://www.collada.org/2005/11/COLLADASchema',version='1.4.1')
    asset = ET.SubElement(root,'asset')
    text(asset,'created','2026-11-29T00:00:00Z')
    text(asset,'modified','2026-11-29T00:00:00Z')
    ET.SubElement(asset,'unit',name='meter',meter='1')
    text(asset,'up_axis','Z_UP')
    effect = ET.SubElement(ET.SubElement(root,'library_effects'),'effect',id='effect')
    technique = ET.SubElement(ET.SubElement(effect,'profile_COMMON'),'technique',sid='common')
    shader = ET.SubElement(technique,'lambert')
    for channel in ('ambient','diffuse'):
        text(ET.SubElement(shader,channel),'color',color)
    mat = ET.SubElement(ET.SubElement(root,'library_materials'),'material',id='material')
    ET.SubElement(mat,'instance_effect',url='#effect')
    geometry = ET.SubElement(ET.SubElement(root,'library_geometries'),'geometry',id='paint')
    mesh = ET.SubElement(geometry,'mesh')
    source = ET.SubElement(mesh,'source',id='positions')
    text(source,'float_array',numbers(vertices)).attrib.update(id='positions-array',count=str(len(vertices)))
    accessor = ET.SubElement(ET.SubElement(source,'technique_common'),'accessor',
                             source='#positions-array',count=str(n),stride='3')
    for axis in 'XYZ':
        ET.SubElement(accessor,'param',name=axis,type='float')
    ET.SubElement(ET.SubElement(mesh,'vertices',id='vertices'),'input',semantic='POSITION',source='#positions')
    triangles = ET.SubElement(mesh,'triangles',count=str(n//3),material='paint_material')
    ET.SubElement(triangles,'input',semantic='VERTEX',source='#vertices',offset='0')
    text(triangles,'p',' '.join(map(str,range(n))))
    scene = ET.SubElement(ET.SubElement(root,'library_visual_scenes'),'visual_scene',id='scene')
    instance = ET.SubElement(ET.SubElement(scene,'node',id='node'),'instance_geometry',url='#paint')
    binding = ET.SubElement(ET.SubElement(instance,'bind_material'),'technique_common')
    ET.SubElement(binding,'instance_material',symbol='paint_material',target='#material')
    ET.SubElement(ET.SubElement(root,'scene'),'instance_visual_scene',url='#scene')
    ET.indent(root)
    return ET.tostring(root,encoding='unicode',xml_declaration=True)+'\n'


def material(visual, color):
    mat = ET.SubElement(visual,'material')
    text(mat,'ambient',color)
    text(mat,'diffuse',color)


def box(world,name,pose,size,color,collision=True):
    model = ET.SubElement(world,'model',name=name)
    text(model,'static','true')
    text(model,'pose',numbers(pose))
    link = ET.SubElement(model,'link',name='body')
    for kind in ('visual','collision') if collision else ('visual',):
        item = ET.SubElement(link,kind,name=kind)
        text(ET.SubElement(ET.SubElement(item,'geometry'),'box'),'size',numbers(size))
        if kind == 'visual':
            material(item,color)
    return model


def generate():
    root = ET.Element('sdf',version='1.9')
    world = ET.SubElement(root,'world',name='competition')
    physics = ET.SubElement(world,'physics',name='physics',type='ignored')
    text(physics,'max_step_size','.002')
    text(physics,'real_time_factor','1')
    for system in ('Physics','UserCommands','SceneBroadcaster','Sensors','Imu'):
        filenames = {'UserCommands':'user-commands','SceneBroadcaster':'scene-broadcaster'}
        plugin = ET.SubElement(world,'plugin',filename='gz-sim-'+filenames.get(system,system.lower())+'-system',
                               name='gz::sim::systems::'+system)
        if system == 'Sensors':
            text(plugin,'render_engine','ogre2')
    scene = ET.SubElement(world,'scene')
    text(scene,'ambient','.4 .4 .4 1')
    text(scene,'background','.15 .18 .22 1')
    light = ET.SubElement(world,'light',name='sun',type='directional')
    for tag,value in (('pose','0 0 15 0 0 0'),('diffuse','.9 .9 .9 1'),
                      ('specular','.1 .1 .1 1'),('direction','-.4 .1 -.9')):
        text(light,tag,value)
    box(world,'ground',(13.7,9,-.05,0,0,0),(30,21,.1),'.06 .06 .06 1')
    for name,color in (('white','1 1 1 1'),):
        model = ET.SubElement(world,'model',name=name+'_paint')
        text(model,'static','true')
        link = ET.SubElement(model,'link',name='paint')
        visual = ET.SubElement(link,'visual',name='paint')
        text(ET.SubElement(ET.SubElement(visual,'geometry'),'mesh'),'uri',
             'competition_assets/'+name+'.dae')
        text(visual,'cast_shadows','false')
        material(visual,color)
    # Use native visual boxes for solid bus paint: Harmonic can discard a
    # COLLADA mesh's diffuse color, even with an explicit material binding.
    for i,quad in enumerate(painting()[1].quads):
        x0,y0 = quad[0]
        x1,y1 = quad[2]
        x,y = point(((x0+x1)/2,(y0+y1)/2))
        box(world,f'bus_lane_{i}',(x,y,.002,0,0,0),
            ((x1-x0)*SCALE,(y1-y0)*SCALE,.001),'.8 .025 .03 1',False)
    # Actual low-profile traversable ramp, shared by the two upper-left lanes.
    for i,(x0,x1,h0,h1) in enumerate(((200,280,0,RAMP_HEIGHT),
                                    (280,360,RAMP_HEIGHT,RAMP_HEIGHT),
                                    (360,440,RAMP_HEIGHT,0))):
        x,y = point(((x0+x1)/2,138.5))
        pitch = -math.atan2(h1-h0,(x1-x0)*SCALE)
        thickness = .04
        z = (h0+h1)/2-thickness/(2*math.cos(pitch))
        box(world,f'ramp_{i}',(x,y,z,0,pitch,0),
            (math.hypot((x1-x0)*SCALE,h1-h0),61*SCALE,thickness),'.06 .06 .06 1')
    # A segmented roof follows the speed curve; legs are outside both lane edges.
    tunnel = trace([(268,298),(324,322,373,385,383,430)])
    for i in range(0,len(tunnel)-1,4):
        a,b = tunnel[i],tunnel[min(i+4,len(tunnel)-1)]
        x,y = point(((a[0]+b[0])/2,(a[1]+b[1])/2))
        yaw = math.atan2(-(b[1]-a[1]),b[0]-a[0])
        length = math.dist(a,b)*SCALE+.025
        box(world,f'tunnel_roof_{i}',(x,y,.58,0,0,yaw),(length,1.16,.05),'.22 .25 .28 1')
        if i % 12 == 0:
            for side in (-1,1):
                box(world,f'tunnel_leg_{i}_{side}',
                    (x-side*.58*math.sin(yaw),y+side*.58*math.cos(yaw),.28,0,0,yaw),
                    (.055,.055,.56),'.22 .25 .28 1')
    # Physical island, with a low curb; ring paint remains visible around it.
    x,y = point(FEATURES['roundabout'])
    island = ET.SubElement(world,'model',name='roundabout_island')
    text(island,'static','true')
    text(island,'pose',numbers((x,y,.025,0,0,0)))
    link = ET.SubElement(island,'link',name='island')
    for kind in ('visual','collision'):
        item = ET.SubElement(link,kind,name=kind)
        cylinder = ET.SubElement(ET.SubElement(item,'geometry'),'cylinder')
        text(cylinder,'radius',str(32*SCALE))
        text(cylinder,'length','.05')
        if kind == 'visual':
            material(item,'.18 .28 .15 1')
    # Static signal props only: no state machine, topic, right-of-way or detector.
    for i,(px,py) in enumerate(((191,749),(226,790),(366,550),(58,785))):
        x,y = point((px,py))
        box(world,f'signal_pole_{i}',(x,y,.22,0,0,0),(.035,.035,.44),'.25 .25 .25 1')
        box(world,f'signal_head_{i}',(x,y,.49,0,0,0),(.065,.07,.16),'.12 .12 .12 1')
        box(world,f'signal_red_{i}',(x,y-.037,.535,0,0,0),(.042,.008,.036),'1 .02 .02 1',False)
    ET.indent(root,space='  ')
    return ET.tostring(root,encoding='unicode',xml_declaration=True)+'\n'


def metadata():
    return {
        'reference': 'User-supplied 1600 x 1065 track sketch; hand-traced approximation',
        'scale_m_per_pixel': SCALE, 'image_origin_px': ORIGIN,
        'nominal_narrow_clear_width_m': 28*SCALE-LINE_WIDTH,
        'line_width_m': LINE_WIDTH, 'ramp_height_m': RAMP_HEIGHT,
        'spawn': [*point(SPAWN_PX),.05,SPAWN_YAW],
        'features': {name:list(point(p)) for name,p in FEATURES.items()},
        'limitations': [
            'No surveyed dimensions or official competition geometry',
            'Signals are static red visual props, without control or ROS topics',
            'Random-start area is fixed geometry; spawn remains deterministic',
            'No route graph, mission, lap counting, parking or traffic behavior',
            'Tunnel and ramp geometry are provisional; no fog weather simulation',
            'Local flat-ground lane projection is not slope compensation',
        ],
    }


def preview(path, paints):
    from PIL import Image, ImageDraw, ImageFont
    image = Image.new('RGB',(1600,1065),(15,15,15))
    draw = ImageDraw.Draw(image)
    for paint,color in zip(paints,('white',(205,20,26))):
        for quad in paint.quads:
            draw.polygon(quad,fill=color)
    draw.ellipse((1210,215,1274,279),fill=(46,71,38))
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',15)
    for name,p in FEATURES.items():
        label = name.replace('_',' ')
        tx = min(p[0]+5,1590-draw.textbbox((0,0),label,font=font)[2])
        draw.text((tx,p[1]+8),label,fill=(90,220,145),font=font)
    x,y = SPAWN_PX
    draw.ellipse((x-5,y-5,x+5,y+5),fill=(255,190,40))
    draw.line((x,y,x+22*math.cos(SPAWN_YAW),y-22*math.sin(SPAWN_YAW)),
              fill=(255,190,40),width=3)
    image.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview',type=Path)
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    assets = directory/'competition_assets'
    assets.mkdir(exist_ok=True)
    paints = painting()
    (assets/'white.dae').write_text(mesh_xml(paints[0]),encoding='utf-8')
    (directory/'competition.sdf').write_text(generate(),encoding='utf-8')
    (directory/'competition_geometry.json').write_text(json.dumps(metadata(),indent=2)+'\n',encoding='utf-8')
    if args.preview:
        preview(args.preview,paints)


if __name__ == '__main__':
    main()