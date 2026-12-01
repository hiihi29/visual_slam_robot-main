#!/usr/bin/env python3
"""Rebuild the deterministic VO room assets, without changing the camera test world.

Pillow creates geometric texture assets; these are ordinary Gazebo materials,
not camera overlays. Run inside the development container.
"""
from copy import deepcopy
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont

PACKAGE = Path(__file__).resolve().parents[1]/'src/robot_gazebo'
MODEL = PACKAGE/'models/vo_room_features'


def element(parent, tag, text=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if text is not None:
        child.text = str(text)
    return child


def texture(name, seed, accent):
    rng = random.Random(seed)
    image = Image.new('RGB', (1792, 512), '#e9e2d1')
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 44)
    small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 28)
    colors = ['#252b34', '#f9f5e8', accent, '#986133', '#27495a']
    # Different layouts per wall, with details down to z=0.05 m. No tiled checkerboard.
    for i in range(92):
        x, y = rng.randrange(18, 1710), rng.randrange(16, 450)
        w, h = rng.randrange(18, 76), rng.randrange(18, 64)
        color = colors[rng.randrange(len(colors))]
        if i % 4 == 0:
            draw.ellipse((x, y, x+w, y+h), fill=color, outline='#181d25', width=3)
        elif i % 4 == 1:
            draw.polygon([(x, y+h), (x+w*.3, y), (x+w, y+h*.8)], fill=color,
                         outline='#181d25')
        else:
            draw.rectangle((x, y, x+w, y+h), fill=color, outline='#181d25', width=3)
            draw.line((x+5, y+5, x+w-5, y+h-5), fill='#d0bb86', width=4)
    # Nonperiodic, readable landmarks at both low and high positions.
    for index, x in enumerate((70, 650, 1250)):
        y = (210, 25, 335)[(index+seed) % 3]
        draw.rectangle((x, y, x+420, y+125), fill=accent, outline='#202630', width=7)
        draw.text((x+15, y+10), f'{name.upper()} {index+1}', font=font, fill='white')
        draw.text((x+18, y+72), f'ZONE {seed}-{index}  /  RGB-D', font=small, fill='#fff2bc')
    image.save(MODEL/'materials/textures'/f'{name}.png')


def box(link, name, position, size, color, collision=True):
    for kind in ('visual', 'collision') if collision else ('visual',):
        item = element(link, kind, name=name+'_'+kind)
        element(item, 'pose', ' '.join(map(str, (*position, 0, 0, 0))))
        geometry = element(item, 'geometry')
        shape = element(geometry, 'box')
        element(shape, 'size', ' '.join(map(str, size)))
        if kind == 'visual':
            material = element(item, 'material')
            for channel in ('ambient', 'diffuse'):
                element(material, channel, ' '.join(map(str, (*color, 1))))


def furniture(world, name, x, y, yaw=0):
    model = element(world, 'model', name=name)
    element(model, 'static', 'true')
    element(model, 'pose', f'{x} {y} 0 0 0 {yaw}')
    return element(model, 'link', name='body')


def main():
    (MODEL/'materials/textures').mkdir(parents=True, exist_ok=True)
    (MODEL/'meshes').mkdir(exist_ok=True)
    # Panel normal +X; explicit UVs avoid relying on primitive-box UV conventions.
    (MODEL/'meshes/wall_panel.obj').write_text(
        'mtllib wall_panel.mtl\nusemtl panel\n'
        'v 0 -2.86 -0.8\nv 0 2.86 -0.8\nv 0 2.86 0.8\nv 0 -2.86 0.8\n'
        'vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 1 0 0\n'
        'f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')
    (MODEL/'meshes/wall_panel.mtl').write_text('newmtl panel\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\n')
    config = ET.Element('model')
    element(config, 'name', 'vo_room_features')
    element(config, 'version', '1.0')
    element(config, 'sdf', 'model.sdf', version='1.8')
    element(config, 'description', 'Four unique UV-mapped wall panels for low RGB-D camera tracking.')
    ET.indent(config)
    ET.ElementTree(config).write(MODEL/'model.config', encoding='utf-8', xml_declaration=True)
    sdf = ET.Element('sdf', version='1.8')
    model = element(sdf, 'model', name='vo_room_features')
    element(model, 'static', 'true')
    link = element(model, 'link', name='panels')
    panels = [('east', 11, '#ac5026', 2.932, 0, math.pi),
              ('north', 23, '#276457', 0, 2.932, -math.pi/2),
              ('west', 37, '#315f91', -2.932, 0, 0),
              ('south', 51, '#75406c', 0, -2.932, math.pi/2)]
    for name, seed, accent, x, y, yaw in panels:
        texture(name, seed, accent)
        visual = element(link, 'visual', name=name)
        element(visual, 'pose', f'{x} {y} .85 0 0 {yaw}')
        mesh = element(element(visual, 'geometry'), 'mesh')
        element(mesh, 'uri', 'model://vo_room_features/meshes/wall_panel.obj')
        material = element(visual, 'material')
        element(material, 'diffuse', '1 1 1 1')
        metal = element(element(material, 'pbr'), 'metal')
        element(metal, 'albedo_map', f'model://vo_room_features/materials/textures/{name}.png')
        element(metal, 'roughness', '1')
        element(metal, 'metalness', '0')
    ET.indent(sdf)
    ET.ElementTree(sdf).write(MODEL/'model.sdf', encoding='utf-8', xml_declaration=True)

    original = ET.parse(PACKAGE/'worlds/indoor_slam.sdf').getroot().find('world')
    root = ET.Element('sdf', version='1.8')
    world = element(root, 'world', name='indoor_mapping')
    for child in original:
        if child.tag == 'include':
            continue
        if child.tag == 'model' and child.get('name') not in {
                'ground', 'north_wall', 'south_wall', 'east_wall', 'west_wall'}:
            continue
        item = deepcopy(child)
        if child.tag == 'model' and child.get('name').endswith('_wall'):
            pose = item.find('pose').text.split()
            pose[2] = '1.0'
            item.find('pose').text = ' '.join(pose)
            for size in item.findall('.//box/size'):
                values = size.text.split()
                values[2] = '2.0'
                size.text = ' '.join(values)
        world.append(item)
    element(element(world, 'include'), 'uri', 'model://vo_room_features')

    wood, dark = (.46,.29,.14), (.12,.15,.18)
    shelf = furniture(world, 'bookcase_north', -1.7, 2.5)
    for x in (-.55,.55):
        box(shelf, f'side_{x}', (x,0,.52), (.055,.38,1.04), wood)
    box(shelf, 'back', (0,.17,.52), (1.15,.035,1.04), wood)
    for row, z in enumerate((.05,.35,.68,1.02)):
        box(shelf, f'shelf_{row}', (0,0,z), (1.15,.38,.035), wood)
    rng = random.Random(123)
    for row, base in enumerate((.075,.375,.705)):
        for i in range(13):
            height = rng.uniform(.12,.24)
            color = tuple(rng.uniform(.12,.85) for _ in range(3))
            box(shelf, f'book_{row}_{i}', (-.48+i*.079,-.025,base+height/2),
                (.045,.25,height), color)
    cabinet = furniture(world, 'cabinet_east', 2.5, 1.35)
    box(cabinet, 'body', (0,0,.4), (.38,.9,.8), (.22,.32,.43))
    for i, y in enumerate((-.29,0,.29)):
        box(cabinet, f'drawer_{i}', (-.205,y,.25), (.025,.25,.32), (.72,.5,.2))
        box(cabinet, f'handle_{i}', (-.228,y,.29), (.025,.09,.025), dark)
    table = furniture(world, 'table_west', -2.2, .45)
    box(table, 'top', (0,0,.66), (.9,.9,.055), wood)
    for i, (x,y) in enumerate(((-.36,-.36),(-.36,.36),(.36,-.36),(.36,.36))):
        box(table, f'leg_{i}', (x,y,.32), (.065,.065,.64), dark)
        for j,z in enumerate((.08,.18,.29)):
            box(table, f'leg_mark_{i}_{j}', (x,y,z), (.069,.069,.035), (.8,.62,.18), False)
    chair = furniture(world, 'chair_southwest', -2.15, -.9)
    box(chair, 'seat', (0,0,.32), (.4,.4,.05), (.28,.47,.58))
    box(chair, 'back', (-.18,0,.52), (.04,.4,.4), (.28,.47,.58))
    for i,(x,y) in enumerate(((-.15,-.15),(-.15,.15),(.15,-.15),(.15,.15))):
        box(chair, f'leg_{i}', (x,y,.15), (.04,.04,.3), dark)
    for i,(x,y,height) in enumerate(((1.95,-2.35,.38),(2.45,-2.3,.6),(.85,2.55,.35))):
        crate = furniture(world, f'crate_{i}', x,y, .12*i)
        box(crate, 'body', (0,0,height/2), (.42,.42,height), (.62,.4,.19))
        for j,z in enumerate((.08,.19,.3)):
            box(crate, f'band_{j}', (0,0,z), (.426,.426,.025), (.14,.22,.29), False)
    start = furniture(world, 'start_marker', 0,0)
    box(start, 'paint', (-.25,0,.001), (.12,.5,.001), (.12,.55,.65), False)
    box(start, 'heading', (0,.28,.001), (.6,.045,.001), (.9,.65,.1), False)
    ET.indent(root)
    ET.ElementTree(root).write(PACKAGE/'worlds/indoor_mapping.sdf', encoding='utf-8', xml_declaration=True)
    print('Generated indoor_mapping.sdf and local vo_room_features assets.')


if __name__ == '__main__':
    main()
