"""Generate the insertion task's circular shell/cylinder and matching HTC display mesh."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

REPOSITORY = Path(__file__).resolve().parents[1]
SEGMENTS = 32
OUTER_RADIUS = .0325
INNER_RADIUS = .0225
HALF_LENGTH = .09
BACK_THICKNESS = .008
PEG_RADIUS = .0175
PEG_LENGTH = .14
TANGENT_HALF_WIDTH = OUTER_RADIUS * math.tan(math.pi / SEGMENTS)
DISPLAY_RADIUS = math.hypot(OUTER_RADIUS, TANGENT_HALF_WIDTH)
RECEIVER_HEIGHT = .99 + DISPLAY_RADIUS + .005
PEG_HEIGHT = .99 + PEG_RADIUS + .005


def generate(htc_project):
    root = ET.Element('mujoco', model='insert_block_round_bodies')
    world = ET.SubElement(root, 'worldbody')
    table = ET.SubElement(world, 'body', name='table', pos='.55 0 .95')
    ET.SubElement(table, 'geom', name='insert_block_table_geom', type='box', size='.4 .35 .04',
                  priority='3', condim='6', friction='.8 .004 .003', solref='.01 1',
                  solimp='.999 .999 .001', margin='0', rgba='.45 .45 .45 1')
    receiver = ET.SubElement(world, 'body', name='receiver', pos=f'.48 .14 {RECEIVER_HEIGHT:.12g}',
                             quat='.7071067811865476 0 0 .7071067811865476')
    ET.SubElement(receiver, 'freejoint', name='receiver_freejoint')
    geometry_names = []
    # A union of convex wall strips preserves the hole. A convex hull of one
    # hollow mesh would instead close the bore. No task mesh assets are needed.
    for index in range(SEGMENTS):
        angle = 2 * math.pi * index / SEGMENTS
        name = f'insert_block_sleeve_wall_{index:02d}'
        geometry_names.append(name)
        middle_radius = (OUTER_RADIUS + INNER_RADIUS) / 2
        ET.SubElement(receiver, 'geom', name=name, type='box',
                      pos=f'0 {middle_radius * math.cos(angle):.12g} {middle_radius * math.sin(angle):.12g}',
                      quat=f'{math.cos(angle / 2):.12g} {math.sin(angle / 2):.12g} 0 0',
                      size=f'{HALF_LENGTH} {(OUTER_RADIUS - INNER_RADIUS) / 2} {TANGENT_HALF_WIDTH:.12g}',
                      mass=str(.035 / SEGMENTS), condim='6', friction='1 .004 .0002',
                      rgba='.15 .35 .85 1')
    back_name = 'insert_block_sleeve_back'
    geometry_names.append(back_name)
    ET.SubElement(receiver, 'geom', name=back_name, type='cylinder',
                  pos=f'{HALF_LENGTH + BACK_THICKNESS / 2} 0 0',
                  quat='.7071067811865476 0 .7071067811865476 0',
                  size=f'{DISPLAY_RADIUS:.12g} {BACK_THICKNESS / 2}', mass='.005',
                  condim='6', friction='1 .004 .0002', rgba='.15 .35 .85 1')
    # Independently tracked top-level frame. Its live pose is derived from the
    # receiver by the task adapter, rather than inherited from a body hierarchy.
    ET.SubElement(world, 'body', name='insert_block_target',
                  pos=f'.48 {.14 - HALF_LENGTH:.12g} {RECEIVER_HEIGHT:.12g}',
                  quat='.7071067811865476 0 0 .7071067811865476')
    peg = ET.SubElement(world, 'body', name='insert_block_object', pos=f'.48 -.16 {PEG_HEIGHT}',
                       quat='.7071067811865476 0 0 .7071067811865476')
    ET.SubElement(peg, 'freejoint', name='insert_block_object_freejoint')
    ET.SubElement(peg, 'geom', name='insert_block_object_geom', type='cylinder',
                  quat='.7071067811865476 0 .7071067811865476 0', size=f'{PEG_RADIUS} {PEG_LENGTH / 2}',
                  mass='.06', condim='6', friction='.8 .004 .003', rgba='.9 .25 .1 1')
    ET.indent(root)
    task_directory = REPOSITORY / 'assets/tasks/insert_block'
    ET.ElementTree(root).write(task_directory / 'scene.xml', encoding='unicode')
    config_path = task_directory / 'task.yaml'
    config = yaml.safe_load(config_path.read_text())
    config.update(target_frame_offset=[-HALF_LENGTH, 0., 0.],
                  insert_object_shape='cylinder', insert_object_length=PEG_LENGTH,
                  insert_object_radius=PEG_RADIUS, insert_object_size=[PEG_LENGTH, 2 * PEG_RADIUS, 2 * PEG_RADIUS],
                  bore_radius_meters=INNER_RADIUS, bore_length_meters=2 * HALF_LENGTH,
                  fit_clearance_meters=0., fit_contact_tolerance_meters=.0005,
                  require_bimanual_grasp=False, require_grasp_during_hold=False,
                  success_rule_version='round_insert_v3',
                  receiver_grip_min_depth_meters=.10,
                  insertion_depth_reference='tip', required_insertion_depth_meters=.05,
                  maximum_insertion_depth_meters=2 * HALF_LENGTH)
    for unused in ('radial_tolerance_meters', 'lateral_tolerance_meters', 'vertical_tolerance_meters', 'axis_tolerance_degrees'):
        config.pop(unused, None)
    config['receiver_drop_failure']['object_geoms'] = geometry_names
    for obj in config['objects']:
        if obj['object_id'] == 'receiver': obj['initial_pose']['position'] = [.48, .14, RECEIVER_HEIGHT]
        elif obj['object_id'] == 'insert_block_object': obj['initial_pose']['position'] = [.48, -.16, PEG_HEIGHT]
        elif obj['object_id'] == 'table': obj['initial_pose']['position'] = [.55, 0., .95]
        elif obj['object_id'] == 'insert_block_target': obj['initial_pose']['position'] = [.48, .14 - HALF_LENGTH, RECEIVER_HEIGHT]
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    if htc_project:
        export = Path(htc_project) / 'Assets/Models/ResearchInsertion'
        export.mkdir(parents=True, exist_ok=True)
        vertices = []
        # Ring vertices are offset half a segment so the bore flats match the
        # collision strips' radial normals. Local +Z is Unity insertion direction.
        for z, radius in [(-HALF_LENGTH, DISPLAY_RADIUS), (HALF_LENGTH + BACK_THICKNESS, DISPLAY_RADIUS),
                          (-HALF_LENGTH, INNER_RADIUS / math.cos(math.pi / SEGMENTS)),
                          (HALF_LENGTH, INNER_RADIUS / math.cos(math.pi / SEGMENTS))]:
            for index in range(SEGMENTS):
                angle = 2 * math.pi * (index + .5) / SEGMENTS
                vertices.append((radius * math.cos(angle), radius * math.sin(angle), z))
        vertices.extend([(0, 0, HALF_LENGTH + BACK_THICKNESS), (0, 0, HALF_LENGTH)])
        faces = []
        for index in range(SEGMENTS):
            following = (index + 1) % SEGMENTS
            # Outward outer wall, inward bore, mouth annulus, solid back faces.
            faces.extend([(index, following, SEGMENTS + following, SEGMENTS + index),
                          (2 * SEGMENTS + index, 3 * SEGMENTS + index, 3 * SEGMENTS + following, 2 * SEGMENTS + following),
                          (index, 2 * SEGMENTS + index, 2 * SEGMENTS + following, following),
                          (SEGMENTS + index, SEGMENTS + following, 4 * SEGMENTS),
                          (3 * SEGMENTS + following, 3 * SEGMENTS + index, 4 * SEGMENTS + 1)])
        # Unity uses clockwise front faces; the OBJ importer converts the asset's basis.
        lines = ['o RoundReceiver', 's 1']
        lines += [f'v {x:.12g} {y:.12g} {z:.12g}' for x, y, z in vertices]
        lines += ['f ' + ' '.join(str(value + 1) for value in face) for face in faces]
        (export / 'RoundReceiver.obj').write_text('\n'.join(lines) + '\n')
        (export / 'RoundInsertion.json').write_text(json.dumps({
            'receiverRadius': DISPLAY_RADIUS, 'receiverHeight': RECEIVER_HEIGHT,
            'receiverHalfLength': HALF_LENGTH, 'pegRadius': PEG_RADIUS,
            'pegLength': PEG_LENGTH, 'pegHeight': PEG_HEIGHT,
        }, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--htc-project', type=Path)
    generate(parser.parse_args().htc_project)
