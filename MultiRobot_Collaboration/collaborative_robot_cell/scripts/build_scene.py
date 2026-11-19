#!/usr/bin/env python3
"""Produce a single visual Gazebo scene (two arms in joint-home poses with grippers).

Robots are static during the visual-layout stage. Grippers are fixed/open, not actuated.
All robot links use FK from the real URDF. This code requires no numpy.
"""
import copy
import math
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SHARE_FILE = ROOT / 'worlds/pick_place_cell_base.sdf'
OUT = ROOT / 'generated/pick_place_two_robots_home.sdf'
BUILD = ROOT / 'generated'
HOME = {
    'shoulder_pan_joint': 0.0,
    'shoulder_lift_joint': -math.pi / 2,
    'elbow_joint': math.pi / 2,
    'wrist_1_joint': -math.pi / 2,
    'wrist_2_joint': -math.pi / 2,
    'wrist_3_joint': 0.0,
}


def run(*args):
    p = subprocess.run(args, capture_output=True, text=True)
    if p.returncode:
        raise RuntimeError(f"Command failed: {' '.join(args)}\n{p.stderr[-3500:]}\n{p.stdout[-2000:]}")
    return p.stdout


def matrix_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def eye():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def pose_matrix(xyz, rpy):
    x, y, z = xyz
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, x],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, y],
            [-sp, cp*sr, cp*cr, z],
            [0, 0, 0, 1]]


def inv_rigid(m):
    out = eye()
    for i in range(3):
        for j in range(3):
            out[i][j] = m[j][i]
        out[i][3] = -sum(m[j][i]*m[j][3] for j in range(3))
    return out


def axis_rotation(axis, angle):
    ax = [float(a) for a in axis]
    n = math.sqrt(sum(a*a for a in ax))
    if n < 1e-9:
        raise ValueError('Invalid joint axis')
    x, y, z = [a/n for a in ax]
    c, s, t = math.cos(angle), math.sin(angle), 1-math.cos(angle)
    r = eye()
    for i, row in enumerate([[t*x*x+c, t*x*y-s*z, t*x*z+s*y],
                             [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
                             [t*x*z-s*y, t*y*z+s*x, t*z*z+c]]):
        for j, value in enumerate(row): r[i][j] = value
    return r


def matrix_pose(m):
    pitch = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(m[2][1], m[2][2])
        yaw = math.atan2(m[1][0], m[0][0])
    else:
        roll = 0
        yaw = math.atan2(-m[0][1], m[1][1])
    return [m[0][3], m[1][3], m[2][3], roll, pitch, yaw]


def urdf_fk(robot, angles):
    """Model-frame transforms for zero/home, including the fixed gripper links."""
    joints = {}
    children = set()
    links = [link.get('name') for link in robot.findall('link')]
    for joint in robot.findall('joint'):
        parent = joint.find('parent').get('link')
        child = joint.find('child').get('link')
        origin = joint.find('origin')
        xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        angle = angles.get(joint.get('name'), 0.0)
        # Prefix is introduced by ur_description; suffix is stable across both robots.
        if joint.get('type') in ('revolute', 'continuous'):
            axis_tag = joint.find('axis')
            axis = (axis_tag.get('xyz', '1 0 0') if axis_tag is not None else '1 0 0').split()
            local = matrix_mul(pose_matrix(xyz, rpy), axis_rotation(axis, angle))
        else:
            local = pose_matrix(xyz, rpy)
        joints[child] = (parent, local)
        children.add(child)
    roots = [l for l in links if l not in children]
    if len(roots) != 1:
        raise RuntimeError(f'Expected one URDF root, got {roots}')
    result = {roots[0]: eye()}
    remaining = dict(joints)
    while remaining:
        progress = False
        for child, (parent, local) in list(remaining.items()):
            if parent in result:
                result[child] = matrix_mul(result[parent], local)
                del remaining[child]
                progress = True
        if not progress:
            raise RuntimeError(f'Cannot resolve joint tree: {remaining}')
    return result


def add_gripper(robot, prefix):
    """Open 2-finger parallel gripper geometry attached to UR tool0 with fixed joints.

    This is physical collision geometry, but not an actuated mechanism yet.
    """
    tool_name = prefix + 'tool0'
    if robot.find(f".//link[@name='{tool_name}']") is None:
        # Fallback for descriptions that did not prefix link names.
        tool_name = 'tool0'
    if robot.find(f".//link[@name='{tool_name}']") is None:
        raise RuntimeError('Cannot find tool0 link to attach gripper')
    components = [
        ('gripper_palm', (0, 0, 0.035), (0.075, 0.075, 0.055), (0.14, 0.16, 0.19, 1)),
        ('gripper_finger_left', (0, 0.050, 0.105), (0.013, 0.015, 0.095), (0.7, 0.72, 0.75, 1)),
        ('gripper_finger_right', (0, -0.050, 0.105), (0.013, 0.015, 0.095), (0.7, 0.72, 0.75, 1)),
    ]
    for suffix, xyz, size, rgba in components:
        name = prefix + suffix
        link = ET.SubElement(robot, 'link', name=name)
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value='0.05')
        inertia = ET.SubElement(inertial, 'inertia')
        for key, val in [('ixx','0.0001'), ('iyy','0.0001'), ('izz','0.0001'),
                         ('ixy','0'), ('ixz','0'), ('iyz','0')]:
            inertia.set(key, val)
        for geometry_tag in ('visual', 'collision'):
            elem = ET.SubElement(link, geometry_tag, name=name+'_'+geometry_tag)
            geometry = ET.SubElement(elem, 'geometry')
            ET.SubElement(geometry, 'box', size=' '.join(map(str, size)))
            if geometry_tag == 'visual':
                ET.SubElement(ET.SubElement(elem, 'material', name=name+'_material'), 'color',
                              rgba=' '.join(map(str, rgba)))
        joint = ET.SubElement(robot, 'joint', name=name+'_fixed', type='fixed')
        ET.SubElement(joint, 'parent', link=tool_name)
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=' '.join(map(str, xyz)), rpy='0 0 0')


def resolve_meshes(model, share):
    replaced = 0
    for uri in model.iter('uri'):
        s = (uri.text or '').strip()
        if s.startswith('package://ur_description/'):
            p = share / s.removeprefix('package://ur_description/')
        elif s.startswith('model://ur_description/'):
            p = share / s.removeprefix('model://ur_description/')
        elif s.startswith('file://'):
            p = Path(s[7:])
        elif s.startswith('/'):
            p = Path(s)
        else:
            continue
        if not p.is_file():
            raise RuntimeError(f'Missing mesh: {s} => {p}')
        uri.text = p.resolve().as_uri()
        replaced += 1
    if replaced < 6:
        raise RuntimeError(f'Only {replaced} mesh URIs detected')
    return replaced


def make_robot(kind, name, prefix, place, share):
    xacro = share / 'urdf/ur.urdf.xacro'
    urdf_path = BUILD / f'{name}_gripper.urdf'
    run('xacro', str(xacro), f'name:={name}', f'ur_type:={kind}',
        f'tf_prefix:={prefix}', 'force_abs_paths:=true', '-o', str(urdf_path))
    robot = ET.parse(urdf_path).getroot()
    add_gripper(robot, prefix)
    # Bake the desired home state into each URDF joint's *origin rotation*.
    # The SDF converter now computes the home link geometry at joint value zero.
    # This works even when SDF link poses use `relative_to` frames.
    matched = set()
    for joint in robot.findall('joint'):
        for suffix, angle in HOME.items():
            if joint.get('name') == suffix or joint.get('name').endswith(suffix):
                if joint.get('type') not in ('revolute', 'continuous'):
                    raise RuntimeError(f'{name}: unexpected type for {joint.get("name")}')
                origin = joint.find('origin')
                if origin is None:
                    origin = ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
                xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
                rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
                axis_tag = joint.find('axis')
                axis = (axis_tag.get('xyz', '1 0 0') if axis_tag is not None else '1 0 0').split()
                baked = matrix_mul(pose_matrix(xyz, rpy), axis_rotation(axis, angle))
                baked_pose = matrix_pose(baked)
                origin.set('xyz', ' '.join(f'{v:.12g}' for v in baked_pose[:3]))
                origin.set('rpy', ' '.join(f'{v:.12g}' for v in baked_pose[3:]))
                matched.add(suffix)
                break
    if matched != set(HOME):
        raise RuntimeError(f'{name}: missing home joints {set(HOME)-matched}')
    ET.ElementTree(robot).write(urdf_path, encoding='unicode', xml_declaration=True)
    converted = run('gz', 'sdf', '-p', str(urdf_path))
    sdf_path = BUILD / f'{name}_gripper.sdf'
    sdf_path.write_text(converted, encoding='utf-8')
    model = ET.fromstring(converted).find('model')
    if model is None:
        raise RuntimeError(f'{name}: URDF conversion returned no model')
    model = copy.deepcopy(model)
    model.set('name', name)
    # Leave normal kinematic joint/frame graph intact; model is static for viewing.
    # Removing joints here can invalidate SDF relative_to links.
    for plugin in list(model.findall('plugin')):
        model.remove(plugin)
    flag = model.find('static')
    if flag is None:
        flag = ET.Element('static')
        model.insert(0, flag)
    flag.text = 'true'
    pose = model.find('pose')
    if pose is None:
        pose = ET.Element('pose')
        model.insert(1, pose)
    pose.text = place
    n = resolve_meshes(model, share)
    visuals = len(model.findall('.//visual'))
    print(f'{name}: {visuals} visuals, {n} mesh paths resolved; home pose baked into URDF joint origins; fixed/open gripper')
    return model


def main():
    for cmd in ('ros2','xacro','gz'):
        if not shutil.which(cmd): raise RuntimeError(f'Cannot find {cmd}')
    BUILD.mkdir(exist_ok=True)
    prefix = Path(run('ros2','pkg','prefix','ur_description').strip())
    share = prefix / 'share/ur_description'
    world_tree = ET.parse(SHARE_FILE)
    world = world_tree.getroot().find('world')
    if world is None: raise RuntimeError('Missing world in source scene')
    world.append(make_robot('ur5', 'ur5_left', 'ur5_', '-1.0 0 0.70 0 0 0', share))
    world.append(make_robot('ur7e', 'ur7e_right', 'ur7e_', '1.0 0 0.70 0 0 3.1415926536', share))
    ET.indent(world_tree, space='  ')
    world_tree.write(OUT, encoding='utf-8', xml_declaration=True)
    run('gz','sdf','-k',str(OUT))
    print('World created:', OUT)
    print('NOTE: Static robot poses / open grippers are visual only. No motion controllers yet.')


if __name__ == '__main__':
    try: main()
    except Exception as exc:
        print('BUILD FAILED:', exc, file=sys.stderr)
        sys.exit(1)
