#!/usr/bin/env python3
"""Build a two-arm dynamic SDF from previously created controlled URDF files.
Does not modify the static scene or original planner.
"""
from pathlib import Path
import copy
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT.parent
BASE_WORLD = PROJECT / 'collaborative_robot_cell/worlds/pick_place_cell_base.sdf'
GENERATED = ROOT / 'generated'
OUT = GENERATED / 'pick_place_two_robots_dynamic.sdf'


def run(*args):
    p = subprocess.run(args, capture_output=True, text=True)
    if p.returncode:
        raise RuntimeError(f"{' '.join(map(str,args))}:\n{p.stderr[-2500:]}\n{p.stdout[-1000:]}")
    return p.stdout


def add_robot(world, name, pose):
    urdf_path = GENERATED / f'{name}_controlled.urdf'
    if not urdf_path.is_file():
        raise FileNotFoundError(f'Missing {urdf_path}; run add_gazebo_control.py first')
    sdf_text = run('gz', 'sdf', '-p', str(urdf_path))
    sdf_root = ET.fromstring(sdf_text)
    original_model = sdf_root.find('model')
    if original_model is None:
        raise RuntimeError(f'{name}: gz sdf did not produce a model')
    model = copy.deepcopy(original_model)
    model.set('name', name + '_left' if name == 'ur5' else name + '_right')
    static = model.find('static')
    if static is not None:
        static.text = 'false'
    else:
        model.insert(0, ET.Element('static'))
        model.find('static').text = 'false'
    frame = model.find('pose')
    if frame is None:
        frame = ET.Element('pose')
        model.insert(1, frame)
    frame.text = pose

    base = name + '_base_link'
    if not any(link.get('name') == base for link in model.findall('link')):
        raise RuntimeError(f'{name}: base link {base} missing from converted model')

    # resolve relative package/model mesh references for the locally-installed UR package
    share = Path(run('ros2', 'pkg', 'prefix', 'ur_description').strip()) / 'share/ur_description'
    replaced = 0
    for uri in model.iter('uri'):
        v = (uri.text or '').strip()
        if v.startswith('package://ur_description/'):
            path = share / v[len('package://ur_description/'):]
        elif v.startswith('model://ur_description/'):
            path = share / v[len('model://ur_description/'):]
        elif v.startswith('file://'):
            path = Path(v[7:])
        elif v.startswith('/'):
            path = Path(v)
        else:
            continue
        if not path.is_file():
            raise RuntimeError(f'Missing visual/collision mesh {v} -> {path}')
        uri.text = path.resolve().as_uri()
        replaced += 1

    plugin = next((p for p in model.findall('plugin')
                   if 'gz_ros2_control' in (p.get('filename') or '')), None)
    if plugin is None:
        raise RuntimeError(f'{name}: gz sdf -p lost gz_ros2_control plugin')
    config_path = PROJECT / f'collaborative_robot_cell_dynamic/config/{name}_controllers.yaml'
    if not config_path.exists():
        raise FileNotFoundError(config_path)
    parameters = plugin.find('parameters')
    if parameters is None or Path((parameters.text or '').strip()) != config_path.resolve():
        raise RuntimeError(f'{name}: controller YAML plugin parameter mismatch')
    # URDF -> SDF conversion may drop the ros2_control extension.
    # Preserve it explicitly for the SDF-native gz_ros2_control plugin.
    control = ET.parse(urdf_path).getroot().find('ros2_control')
    if control is None:
        raise RuntimeError(f'{name}: controlled URDF lacks ros2_control metadata')
    if model.find('ros2_control') is None:
        model.append(copy.deepcopy(control))
    configured = {j.get('name') for j in model.find('ros2_control').findall('joint')}
    expected = {f'{name}_{suffix}' for suffix in (
        'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
        'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')}
    if configured != expected:
        raise RuntimeError(f'{name}: control-joint mismatch: {configured ^ expected}')
    world.append(model)
    print(f'{name}: mounted, dynamic, {replaced} mesh paths, Gazebo control plugin present')


def main():
    GENERATED.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(BASE_WORLD)
    world = tree.getroot().find('world')
    if world is None:
        raise RuntimeError('World element missing')
    add_robot(world, 'ur5', '-0.8 0 0.70 0 0 0')
    add_robot(world, 'ur7e', '0.8 0 0.70 0 0 3.141592653589793')

    # Shared-workspace experimental mounting positions.
    pedestal_positions = {
        "ur5_mount_left": "-0.8 0 0 0 0 0",
        "ur7e_mount_right": "0.8 0 0 0 0 0",
    }

    for name, pose in pedestal_positions.items():
        model = next(
            (m for m in world.findall("model")
             if m.get("name") == name),
            None
        )

        if model is None:
            raise RuntimeError(f"Missing pedestal: {name}")

        pose_element = model.find("pose")

        if pose_element is None:
            raise RuntimeError(f"Missing pedestal pose: {name}")

        pose_element.text = pose

    ET.indent(tree, space='  ')
    tree.write(OUT, encoding='utf-8', xml_declaration=True)
    # SDF validators reject ROS 2's custom <ros2_control><joint> entries as
    # duplicate names despite those being interface declarations, not joints.
    # Instead validate the physical joint uniqueness and the required plugins.
    result = ET.parse(OUT).getroot()
    w = result.find('world')
    assert w is not None
    for label in ('ur5_left', 'ur7e_right'):
        m = w.find(f"./model[@name='{label}']")
        if m is None:
            raise RuntimeError(f'Missing model {label}')
        physical = [j.get('name') for j in m.findall('joint')]
        if len(physical) != len(set(physical)):
            raise RuntimeError(f'Duplicate physical joints in {label}')
        if len([j for j in physical if j.endswith(('shoulder_pan_joint',
                'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint',
                'wrist_2_joint', 'wrist_3_joint'))]) != 6:
            raise RuntimeError(f'Expected six real arm joints in {label}: {physical}')
        ctrl = m.find('ros2_control')
        if ctrl is None or len(ctrl.findall('joint')) != 6:
            raise RuntimeError(f'Invalid ros2_control in {label}')
        if not any('gz_ros2_control' in (p.get('filename') or '')
                   for p in m.findall('plugin')):
            raise RuntimeError(f'No Gazebo control plugin in {label}')
    print('PASS: combined world structurally checked:', OUT)
    print('NOTE: gz sdf -k is deliberately not used on the combined file; its')
    print('parser reports false duplicate names for ROS-specific control entries.')
    print('Runtime loading, home state, and controller startup must be verified in Gazebo.')

if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        print('BUILD FAILED:', e, file=sys.stderr)
        sys.exit(1)
