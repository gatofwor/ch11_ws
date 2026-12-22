#!/usr/bin/env python3
"""Run from an unpacked workspace. Needs python3-yaml, numpy and xacro."""

import ast
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml

root = Path(__file__).resolve().parents[1]
src = root / 'src'
desc = src / 'my_arm_description'
cfg = src / 'my_arm_moveit_config/config'
sys.path.insert(0, str(src / 'my_arm_examples/scripts'))
from fk import fk

for p in src.rglob('*'):
    if p.suffix == '.py':
        ast.parse(p.read_text(), filename=str(p))
    if p.suffix in ['.srdf', '.sdf', '.xml']:
        ET.parse(p)
    if p.suffix in ['.yaml', '.rviz']:
        yaml.safe_load(p.read_text())
print('Python / XML / YAML: OK', flush=True)


def vector(txt):
    return np.fromstring(txt, sep=' ')


def model_fk(robot, q):
    # Follow the actual URDF from the world root. All joint origins have zero RPY.
    position, rotation = np.zeros(3), np.eye(3)
    parent = 'world'
    for name, angle in zip(['world_to_arm', *arm, 'ee_joint'], [0, *q, 0]):
        j = robot.find(f"joint[@name='{name}']")
        assert j.find('parent').get('link') == parent
        parent = j.find('child').get('link')
        position += rotation @ vector(j.find('origin').get('xyz'))
        if j.get('type') == 'revolute':
            x, y, z = vector(j.find('axis').get('xyz'))
            k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            rotation = rotation @ (np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k))
    assert parent == 'ee_link'
    return position


arm = [f'joint_{i}' for i in range(1, 5)]
fingers = ['left_finger_joint', 'right_finger_joint']
controllers = desc / 'config/arm_controllers.yaml'
control = yaml.safe_load(controllers.read_text())
for hand in (False, True):
    suffix = '_hand' if hand else ''
    model = xacro.process_file(
        str(desc / 'urdf/my_arm.urdf.xacro'),
        mappings={'gripper': str(hand).lower(), 'controllers': str(controllers)},
    )
    robot = ET.fromstring(model.toxml())
    states = ET.parse(cfg / f'my_arm{suffix}.srdf')
    limits = yaml.safe_load((cfg / f'joint_limits{suffix}.yaml').read_text())['joint_limits']
    moveit = yaml.safe_load((cfg / f'moveit_controllers{suffix}.yaml').read_text())
    manager = moveit['moveit_simple_controller_manager']
    joints = arm + fingers if hand else arm
    assert [j.get('name') for j in robot.findall('ros2_control/joint')] == joints
    assert set(limits) == set(joints)
    assert len(manager['controller_names']) == (2 if hand else 1)
    for name in manager['controller_names']:
        expected = arm if name == 'arm_controller' else fingers
        assert manager[name]['joints'] == control[name]['ros__parameters']['joints'] == expected
    for link in robot.findall('link'):
        if link.get('name') not in ('world', 'ee_link'):
            inertia = link.find('inertial/inertia')
            assert all(float(inertia.get(k)) > 0 for k in ('ixx', 'iyy', 'izz'))
    for state in states.findall('group_state'):
        q = {}
        for joint in state.findall('joint'):
            name, value = joint.get('name'), float(joint.get('value'))
            bound = robot.find(f"joint[@name='{name}']/limit")
            assert float(bound.get('lower')) <= value <= float(bound.get('upper'))
            q[name] = value
        if state.get('group') == 'arm':
            values = [q[name] for name in arm]
            assert np.allclose(model_fk(robot, values), fk(*values), atol=1e-9, rtol=0)
    for values in ([0.6, 0.7, 0.9, 0], [0, 0, 0, 0]):
        assert np.allclose(model_fk(robot, values), fk(*values), atol=1e-9, rtol=0)
    print('gripper =', hand, 'URDF / SRDF / limits / controllers / FK: OK', flush=True)

panel = ET.parse(cfg / 'board.sdf').find('model/link')
center = vector(panel.findtext('pose'))[:3]
size = vector(panel.findtext('collision/geometry/box/size'))
assert np.allclose(size, vector(panel.findtext('visual/geometry/box/size')))
# One point on the mid-state forearm centreline lies inside the panel.
p = np.array([0.25 * np.sin(1.1), 0, 0.13 + 0.25 * np.cos(1.1)])
p += (center[0] - p[0]) * np.array([1, 0, 1 / np.tan(1.65)])
assert np.all(np.abs(p - center) < size / 2)
print('Midpoint forearm intersects board at', p, flush=True)
subprocess.run([sys.executable, str(root / 'tools/test_action.py')], check=True)
