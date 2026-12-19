"""Build a local world from the exact X500, systems and airframe shipped with PX4."""
from math import radians
import os
from pathlib import Path
from xml.etree import ElementTree as ET

PX4 = Path('/opt/px4')
GZ = PX4 / 'Tools/simulation/gz'
MOUNT = (0.18, 0., 0.02)  # assumed depth optical centre relative to base_link (FLU)
SCENE = os.getenv('FRONTARC_SCENE', 'pillar')
PILLAR = {'pillar': (1.45, 0., 1.5), 'left': (1.5, .08, 1.5),
          'right': (1.4, -.08, 1.5), 'clear': None, 'blocked': (1.45, 0., 1.5)}[SCENE]
SIZE = (0.24, 9.9 if SCENE == 'blocked' else 0.26, 3.0)
# X500 rotor centres (+/-0.174, +/-0.174), 0.2793 m swept diameters, 0.06 m up.
# Round the enclosing sphere outwards to cover tilt and interpolation.
ENVELOPE = 0.40


def numbers(values):
    return ' '.join(map(str, values))


def contacts(link):
    sensor = ET.SubElement(link, 'sensor', name='contacts', type='contact')
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = 'collision'


def box(world, name, centre, size):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = numbers(centre) + ' 0 0 0'
    link = ET.SubElement(model, 'link', name='link')
    for kind in ('visual', 'collision'):
        geom = ET.SubElement(ET.SubElement(link, kind, name=kind), 'geometry')
        ET.SubElement(ET.SubElement(geom, 'box'), 'size').text = numbers(size)
    contacts(link)


def create_world(path, pillar=PILLAR):
    sdf = ET.parse(GZ / 'worlds/default.sdf')
    world = sdf.find('world')
    # PX4 also bundles optional optical flow / video plugins, unused for depth.
    systems = ET.parse(PX4 / 'src/modules/simulation/gz_bridge/server.config')
    for system in systems.findall('plugins/plugin'):
        if system.get('filename').startswith('gz-sim-'):
            # These selectors belong to server.config, not to SDF plugins.
            system.attrib.pop('entity_name', None)
            system.attrib.pop('entity_type', None)
            world.append(system)
    contacts(world.find("model[@name='ground_plane']/link"))
    box(world, 'front', (6.5, 0, 2), (0.1, 10, 4))
    box(world, 'rear', (-3.5, 0, 2), (0.1, 10, 4))
    box(world, 'left', (1.5, 5, 2), (10, 0.1, 4))
    box(world, 'right', (1.5, -5, 2), (10, 0.1, 4))
    box(world, 'ceiling', (1.5, 0, 4), (10, 10, 0.1))
    if pillar is not None:
        box(world, 'pillar', pillar, SIZE)

    def model(name):
        return ET.parse(GZ / 'models' / name / 'model.sdf').find('model')

    # Flatten the two merged includes to mount a camera on the existing base link.
    vehicle = model('x500_base')
    vehicle.set('name', 'frontarc')
    # The forward depth sensor cannot see its own airframe. Skip its detailed
    # display meshes on software renderers. Retain all collision and dynamics.
    for link in vehicle.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    for parent in ('x500', 'x500_vision'):
        vehicle.extend(model(parent).findall('plugin'))
    body = vehicle.find("link[@name='base_link']")
    body.append(ET.fromstring(f"""
      <sensor name="d455_depth" type="depth_camera">
        <pose>{numbers(MOUNT)} 0 0 0</pose>
        <topic>/sitl/d455</topic>
        <always_on>true</always_on>
        <update_rate>30</update_rate>
        <camera>
          <horizontal_fov>{radians(87)}</horizontal_fov>
          <image><width>848</width><height>480</height></image>
          <clip><near>0.01</near><far>10</far></clip>
          <depth_camera><clip><near>0.35</near><far>10</far></clip></depth_camera>
        </camera>
      </sensor>"""))
    world.append(vehicle)
    ET.indent(sdf)
    sdf.write(path, encoding='utf-8', xml_declaration=True)
