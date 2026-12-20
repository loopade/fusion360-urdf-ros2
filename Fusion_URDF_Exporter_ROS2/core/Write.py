# -*- coding: utf-8 -*-
"""
Created on Sun May 12 20:46:26 2019

@author: syuntoku
"""

import adsk, os
from xml.etree.ElementTree import Element, SubElement
from . import Link, Joint, launch_templates
from ..utils import utils

def write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict, appearance_dict=None):
    """
    Write links information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: vacant dict
        xyz information of the each link
    file_name: str
        urdf full path
    inertial_dict:
        information of the each inertial
    appearance_dict: dict
        {link name: {material, rgba, label}}，由 Appearance.make_appearance_dict 生成。
        为空时退回旧的统一 silver 材质。

    Note
    ----------
    In this function, links_xyz_dict is set for write_joint_tran_urdf.
    The origin of the coordinate of center_of_mass is the coordinate of the link
    """
    appearance_dict = appearance_dict or {}

    def rpy_matrix(rpy):
        import math
        r_, p_, y_ = rpy
        cr_, sr_ = math.cos(r_), math.sin(r_)
        cp_, sp_ = math.cos(p_), math.sin(p_)
        cy_, sy_ = math.cos(y_), math.sin(y_)
        return [[cy_ * cp_, cy_ * sp_ * sr_ - sy_ * cr_, cy_ * sp_ * cr_ + sy_ * sr_],
                [sy_ * cp_, sy_ * sp_ * sr_ + cy_ * cr_, sy_ * sp_ * cr_ - cy_ * sr_],
                [-sp_, cp_ * sr_, cp_ * cr_]]

    def to_link_frame(world_delta, rpy_world):
        """世界坐标系的质心位移转到 link 局部坐标系（旋转矩阵的转置）。"""
        R = rpy_matrix(rpy_world)
        return [sum(R[k][i] * world_delta[k] for k in range(3)) for i in range(3)]

    def material_of(link_name):
        entry = appearance_dict.get(link_name)
        return entry['material'] if entry else 'silver'

    with open(file_name, mode='a', encoding='utf-8', newline='') as f:
        # for base_link
        center_of_mass = inertial_dict['base_link']['center_of_mass']
        link = Link.Link(name='base_link', xyz=[0,0,0],
            center_of_mass=center_of_mass, repo=repo,
            mass=inertial_dict['base_link']['mass'],
            inertia_tensor=inertial_dict['base_link']['inertia'],
            material=material_of('base_link'))
        links_xyz_dict[link.name] = link.xyz
        link.make_link_xml()
        f.write(link.link_xml)
        f.write('\n')

        # others
        for joint in joints_dict:
            name = joints_dict[joint]['child']
            world_delta = [i - j for i, j in zip(
                inertial_dict[name]['center_of_mass'], joints_dict[joint]['xyz'])]
            center_of_mass = to_link_frame(
                world_delta, joints_dict[joint].get('rpy_world', [0.0, 0.0, 0.0]))
            link = Link.Link(name=name, xyz=joints_dict[joint]['xyz'],\
                center_of_mass=center_of_mass,\
                repo=repo, mass=inertial_dict[name]['mass'],\
                inertia_tensor=inertial_dict[name]['inertia'],\
                material=material_of(name))
            links_xyz_dict[link.name] = link.xyz
            link.make_link_xml()
            f.write(link.link_xml)
            f.write('\n')


def write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name):
    """
    Write joints and transmission information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    with open(file_name, mode='a', encoding='utf-8', newline='') as f:
        for j in joints_dict:
            parent = joints_dict[j]['parent']
            child = joints_dict[j]['child']
            joint_type = joints_dict[j]['type']
            upper_limit = joints_dict[j]['upper_limit']
            lower_limit = joints_dict[j]['lower_limit']
            try:
                xyz = joints_dict[j].get('joint_origin')
                if xyz is None:
                    xyz = [round(p-c, 6) for p, c in \
                        zip(links_xyz_dict[parent], links_xyz_dict[child])]
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox(
                    f"There seems to be an error with the connection between\n\n"
                    f"{parent}\nand\n{child}\n\n"
                    f"Check whether the connections\n"
                    f"parent=component2={parent}\nchild=component1={child}\n"
                    "are correct or if you need to swap component1<=>component2",
                    "Error!"
                )
                quit()

            joint = Joint.Joint(name=j, joint_type = joint_type, xyz=xyz, \
            axis=joints_dict[j]['axis'], parent=parent, child=child, \
            upper_limit=upper_limit, lower_limit=lower_limit,
            rpy=joints_dict[j].get('rpy', [0.0, 0.0, 0.0]),
            mimic=joints_dict[j].get('mimic'))
            joint.make_joint_xml()
            joint.make_transmission_xml()
            f.write(joint.joint_xml)
            f.write('\n')

def write_frame_links(frames, file_name):
    """Write user-coordinate-system frames as pure frame links.

    frames: {name: {name, parent, xyz, rpy, source}}. These links carry no STL,
    no <visual>/<collision> and no <inertial>; they only define a coordinate
    frame published by TF. A frame is not a physical body, so it has no mass.
    Downstream MJCF builders must tolerate a link without inertia (fixed joint,
    no actuator); no fake inertia is injected here.
    """
    with open(file_name, mode='a', encoding='utf-8', newline='') as f:
        for name in frames:
            link = Element('link')
            link.attrib = {'name': name}
            f.write("\n".join(utils.prettify(link).split("\n")[1:]))
            f.write('\n')


def write_frame_joints(frames, file_name):
    """Write each frame as a fixed joint under its owner component link."""
    with open(file_name, mode='a', encoding='utf-8', newline='') as f:
        for name, fr in frames.items():
            joint = Joint.Joint(name=name + '_joint', joint_type='fixed',
                                xyz=fr['xyz'], axis=[0, 0, 0],
                                parent=fr['parent'], child=name,
                                upper_limit=0.0, lower_limit=0.0, rpy=fr['rpy'])
            joint.make_joint_xml()
            f.write(joint.joint_xml)
            f.write('\n')


def write_gazebo_endtag(file_name):
    """
    Write about gazebo_plugin and the </robot> tag at the end of the urdf


    Parameters
    ----------
    file_name: str
        urdf full path
    """
    with open(file_name, mode='a', encoding='utf-8', newline='') as f:
        f.write('</robot>\n')


def write_urdf(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir, appearance_dict=None, frames=None):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.xacro'  # the name of urdf file
    repo = package_name + '/meshes/'  # the repository of binary stl files
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/materials.xacro" />'.format(package_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.trans" />'.format(package_name, robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.gazebo" />'.format(package_name, robot_name))
        f.write('\n')

    write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict, appearance_dict)
    write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name)
    if frames:
        write_frame_links(frames, file_name)
        write_frame_joints(frames, file_name)
    write_gazebo_endtag(file_name)

def write_urdf_sim(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir, appearance_dict=None, frames=None):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.xacro'  # the name of urdf file
    repo = package_name + '/meshes/'  # the repository of binary stl files
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/materials.xacro" />'.format(package_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.ros2control" />'.format(package_name, robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.gazebo" />'.format(package_name, robot_name))
        f.write('\n')

    write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict, appearance_dict)
    write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name)
    if frames:
        write_frame_links(frames, file_name)
        write_frame_joints(frames, file_name)
    write_gazebo_endtag(file_name)


def write_materials_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir, appearance_dict=None):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    # 每个 link 一个材质，按颜色去重后统一写进 materials.xacro。
    materials = {}
    for entry in (appearance_dict or {}).values():
        materials.setdefault(entry['material'], entry)
    if not materials:
        materials['silver'] = {'rgba': (0.700, 0.700, 0.700, 1.000), 'label': 'silver'}

    file_name = save_dir + '/urdf/materials.xacro'  # the name of urdf file
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')
        for name in sorted(materials):
            entry = materials[name]
            rgba = entry['rgba']
            # XML 注释里不能出现 "--"；外观名可能带连字符，做一次替换。
            label = (entry.get('label') or name).replace('--', '-')
            f.write('<!-- {} -->\n'.format(label))
            f.write('<material name="{}">\n'.format(name))
            f.write('  <color rgba="{:.6f} {:.6f} {:.6f} {:.6f}"/>\n'.format(*rgba))
            f.write('</material>\n')
            f.write('\n')
        f.write('</robot>\n')

def write_transmissions_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    """
    Write joints and transmission information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    file_name = save_dir + '/urdf/{}.trans'.format(robot_name)  # the name of urdf file
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')

        for j in joints_dict:
            parent = joints_dict[j]['parent']
            child = joints_dict[j]['child']
            joint_type = joints_dict[j]['type']
            upper_limit = joints_dict[j]['upper_limit']
            lower_limit = joints_dict[j]['lower_limit']
            try:
                xyz = [round(p-c, 6) for p, c in \
                    zip(links_xyz_dict[parent], links_xyz_dict[child])]  # xyz = parent - child
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox(
                    f"There seems to be an error with the connection between\n\n"
                    f"{parent}\nand\n{child}\n\n"
                    f"Check whether the connections\n"
                    f"parent=component2={parent}\nchild=component1={child}\n"
                    "are correct or if you need to swap component1<=>component2",
                    "Error!"
                )
                quit()

            joint = Joint.Joint(name=j, joint_type = joint_type, xyz=xyz, \
            axis=joints_dict[j]['axis'], parent=parent, child=child, \
            upper_limit=upper_limit, lower_limit=lower_limit)
            if joint_type != 'fixed':
                joint.make_transmission_xml()
                f.write(joint.tran_xml)
                f.write('\n')

        f.write('</robot>\n')


def write_ros2control_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    """
    Write joints and ros2 control information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    file_name = save_dir + '/urdf/{}.ros2control'.format(robot_name)  # the name of urdf file
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')

        '''
        for j in joints_dict:
            parent = joints_dict[j]['parent']
            child = joints_dict[j]['child']
            joint_type = joints_dict[j]['type']
            upper_limit = joints_dict[j]['upper_limit']
            lower_limit = joints_dict[j]['lower_limit']
            try:
                xyz = [round(p-c, 6) for p, c in \
                    zip(links_xyz_dict[parent], links_xyz_dict[child])]  # xyz = parent - child
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox(
                    f"There seems to be an error with the connection between\n\n"
                    f"{parent}\nand\n{child}\n\n"
                    f"Check whether the connections\n"
                    f"parent=component2={parent}\nchild=component1={child}\n"
                    "are correct or if you need to swap component1<=>component2",
                    "Error!"
                )
                quit()

            joint = Joint.Joint(name=j, joint_type = joint_type, xyz=xyz, \
            axis=joints_dict[j]['axis'], parent=parent, child=child, \
            upper_limit=upper_limit, lower_limit=lower_limit)
            if joint_type != 'fixed':
                joint.make_transmission_xml()
                f.write(joint.tran_xml)
                f.write('\n')
        '''
        f.write('</robot>\n')



def write_gazebo_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.gazebo'  # the name of urdf file
    repo = robot_name + '/meshes/'  # the repository of binary stl files
    #repo = package_name + '/' + robot_name + '/bin_stl/'  # the repository of binary stl files
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:property name="body_color" value="Gazebo/Silver" />\n')
        f.write('\n')

        gazebo = Element('gazebo')
        plugin = SubElement(gazebo, 'plugin')
        plugin.attrib = {'name':'control', 'filename':'libgazebo_ros_control.so'}
        gazebo_xml = "\n".join(utils.prettify(gazebo).split("\n")[1:])
        f.write(gazebo_xml)

        # for base_link
        f.write('<gazebo reference="base_link">\n')
        f.write('  <material>${body_color}</material>\n')
        f.write('  <mu1>0.2</mu1>\n')
        f.write('  <mu2>0.2</mu2>\n')
        f.write('  <self_collide>true</self_collide>\n')
        f.write('  <gravity>true</gravity>\n')
        f.write('</gazebo>\n')
        f.write('\n')

        # others
        for joint in joints_dict:
            name = joints_dict[joint]['child']
            f.write('<gazebo reference="{}">\n'.format(name))
            f.write('  <material>${body_color}</material>\n')
            f.write('  <mu1>0.2</mu1>\n')
            f.write('  <mu2>0.2</mu2>\n')
            f.write('  <self_collide>true</self_collide>\n')
            f.write('</gazebo>\n')
            f.write('\n')

        f.write('</robot>\n')

def write_gazebo_sim_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.gazebo'  # the name of urdf file
    repo = robot_name + '/meshes/'  # the repository of binary stl files
    #repo = package_name + '/' + robot_name + '/bin_stl/'  # the repository of binary stl files
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:property name="body_color" value="Gazebo/Silver" />\n')
        f.write('\n')

        #gazebo = Element('gazebo')
        #plugin = SubElement(gazebo, 'plugin')
        #plugin.attrib = {'name':'control', 'filename':'libgazebo_ros_control.so'}
        #gazebo_xml = "\n".join(utils.prettify(gazebo).split("\n")[1:])
        #f.write(gazebo_xml)

        # for base_link
        f.write('<gazebo reference="base_link">\n')
        f.write('  <material>${body_color}</material>\n')
        f.write('  <mu1>0.2</mu1>\n')
        f.write('  <mu2>0.2</mu2>\n')
        f.write('  <self_collide>true</self_collide>\n')
        f.write('  <gravity>true</gravity>\n')
        f.write('</gazebo>\n')
        f.write('\n')

        # others
        for joint in joints_dict:
            name = joints_dict[joint]['child']
            f.write('<gazebo reference="{}">\n'.format(name))
            f.write('  <material>${body_color}</material>\n')
            f.write('  <mu1>0.2</mu1>\n')
            f.write('  <mu2>0.2</mu2>\n')
            f.write('  <self_collide>true</self_collide>\n')
            f.write('</gazebo>\n')
            f.write('\n')

        f.write('</robot>\n')



def write_display_launch(package_name, robot_name, save_dir):
    """
    write display launch file "save_dir/launch/display.launch"


    Parameter
    ---------
    robot_name: str
    name of the robot
    save_dir: str
    path of the repository to save
    """
    try: os.mkdir(save_dir + '/launch')
    except: pass

    file_text = launch_templates.get_display_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, 'launch', 'display.launch.py')
    # ROS 2 在 WSL 中按 UTF-8 读取 Python 启动文件，不能使用 Windows 默认 GBK。
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write(file_text)

def write_gazebo_launch(package_name, robot_name, save_dir):
    """
    write gazebo launch file "save_dir/launch/gazebo.launch"


    Parameter
    ---------
    robot_name: str
        name of the robot
    save_dir: str
        path of the repository to save
    """

    try: os.mkdir(save_dir + '/launch')
    except: pass

    file_text = launch_templates.get_gazebo_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, 'launch', 'gazebo.launch.py')
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write(file_text)


def write_gazebo_sim_launch(package_name, robot_name, save_dir):
    """
    write gazebo launch file "save_dir/launch/gazebo.launch"


    Parameter
    ---------
    robot_name: str
        name of the robot
    save_dir: str
        path of the repository to save
    """

    try: os.mkdir(save_dir + '/launch')
    except: pass

    file_text = launch_templates.get_gazebo_sim_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, 'launch', 'gazebo.launch.py')
    with open(file_name, mode='w', encoding='utf-8', newline='') as f:
        f.write(file_text)
