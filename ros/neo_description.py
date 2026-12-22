# SPDX-License-Identifier: MIT
"""Adapt installed ROS descriptions to the simulator's base and joint conventions."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


def _file(package, name):
    return Path(get_package_share_directory(package)) / 'urdf' / name


def _expand(package, filename, **args):
    return ET.fromstring(xacro.process_file(str(_file(package, filename)), mappings=args).toxml())


def _fixed(robot, parent, child, offset=0):
    ET.SubElement(robot, 'link', name=child)
    joint = ET.SubElement(robot, 'joint', name='to_' + child, type='fixed')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=child)
    ET.SubElement(joint, 'origin', xyz=f'0 0 {offset}')


def robot_description(model, *, mock=False):
    """Keep vendor meshes external. Only the Panda mock can load a simulated system."""
    if mock and model != 'panda':
        raise ValueError('Only the Panda has a ros2_control mock')
    if model == 'panda':
        robot = ET.parse(_file('moveit_resources_panda_description', 'panda.urdf')).getroot()
        names = [f'panda_joint{i}' for i in range(1, 8)]
        _fixed(robot, 'panda_link0', 'base_link')
        _fixed(robot, 'panda_link8', 'neo_tip')
        # The seven joint interface ends at the flange. Park the two fingers.
        for i, y in ((1, 0.02), (2, -0.02)):
            finger = robot.find(f"joint[@name='panda_finger_joint{i}']")
            finger.set('type', 'fixed')
            finger.find('origin').set('xyz', f'0 {y} 0.0584')
            for tag in ('axis', 'limit', 'mimic'):
                for item in finger.findall(tag):
                    finger.remove(item)
    elif model == 'ur5e':
        robot = _expand('ur_description', 'ur.urdf.xacro', name='ur5e', ur_type='ur5e')
        names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
        # UR's DH origin is "base", rotated by pi relative to the ROS base_link.
        robot.find("link[@name='base_link']").set('name', 'ur_base_link')
        for element in robot.findall(".//*[@link='base_link']"):
            element.set('link', 'ur_base_link')
        _fixed(robot, 'base', 'base_link')
        _fixed(robot, 'wrist_3_link', 'neo_tip')
    elif model == 'iiwa14':
        robot = _expand('kuka_lbr_iiwa_support', 'lbr_iiwa14_r820.urdf.xacro', mode='mock')
        names = [f'joint_{i}' for i in range(1, 8)]
        # The DH preset uses +Y at joint 4 and a 126 mm terminal offset.
        robot.find("joint[@name='joint_4']/axis").set('xyz', '0 1 0')
        _fixed(robot, 'flange', 'neo_tip', 0.126 - 0.152)
        # The KUKA visual STLs are uncoloured.
        for link in robot.findall('link'):
            for visual in link.findall('visual'):
                if visual.find('material') is None:
                    dark = link.get('name') in ('base_link', 'link_7')
                    material = ET.SubElement(visual, 'material', name=link.get('name') + '_finish')
                    colour = '0.16 0.17 0.18 1' if dark else '1 0.31 0.04 1'
                    ET.SubElement(material, 'color', rgba=colour)
    else:
        raise ValueError(f'No ROS description for {model}')

    for i, name in enumerate(names, 1):
        joint = robot.find(f"joint[@name='{name}']")
        if joint is None or joint.get('type') != 'revolute':
            raise ValueError(f'Unexpected {model} description at {name}')
        joint.set('name', f'joint_{i}')
    for hardware in robot.findall('ros2_control'):
        robot.remove(hardware)
    if mock:
        control = _expand('neo_controller', 'panda.urdf.xacro')
        robot.append(control.find('ros2_control'))
    return ET.tostring(robot, encoding='unicode')
