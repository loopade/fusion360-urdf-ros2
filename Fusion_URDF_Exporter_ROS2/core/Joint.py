# -*- coding: utf-8 -*-
"""
Created on Sun May 12 20:17:17 2019

@author: syuntoku
"""

import adsk, re, math
from xml.etree.ElementTree import Element, SubElement
from ..utils import utils

class Joint:
    def __init__(self, name, xyz, axis, parent, child, joint_type, upper_limit, lower_limit, rpy=None, mimic=None):
        """
        Attributes
        ----------
        name: str
            name of the joint
        type: str
            type of the joint(ex: rev)
        xyz: [x, y, z]
            coordinate of the joint
        axis: [x, y, z]
            coordinate of axis of the joint
        parent: str
            parent link
        child: str
            child link
        joint_xml: str
            generated xml describing about the joint
        tran_xml: str
            generated xml describing about the transmission
        """
        self.name = name
        self.type = joint_type
        self.xyz = xyz
        self.parent = parent
        self.child = child
        self.joint_xml = None
        self.tran_xml = None
        self.axis = axis  # for 'revolute' and 'continuous'
        self.upper_limit = upper_limit  # for 'revolute' and 'prismatic'
        self.lower_limit = lower_limit  # for 'revolute' and 'prismatic'
        self.rpy = rpy or [0.0, 0.0, 0.0]
        # mimic 保存 Fusion 运动链接生成的从动关节关系。
        self.mimic = mimic
        
    def make_joint_xml(self):
        """
        Generate the joint_xml and hold it by self.joint_xml
        """
        joint = Element('joint')
        joint.attrib = {'name':self.name, 'type':self.type}
        
        origin = SubElement(joint, 'origin')
        origin.attrib = {'xyz':' '.join([str(_) for _ in self.xyz]),
                         'rpy':' '.join([str(_) for _ in self.rpy])}
        parent = SubElement(joint, 'parent')
        parent.attrib = {'link':self.parent}
        child = SubElement(joint, 'child')
        child.attrib = {'link':self.child}
        if self.type == 'revolute' or self.type == 'continuous' or self.type == 'prismatic':        
            axis = SubElement(joint, 'axis')
            axis.attrib = {'xyz':' '.join([str(_) for _ in self.axis])}
        if self.type == 'revolute' or self.type == 'prismatic':
            limit = SubElement(joint, 'limit')
            limit.attrib = {'upper': str(self.upper_limit), 'lower': str(self.lower_limit),
                            'effort': '100', 'velocity': '100'}
        if self.mimic:
            mimic = SubElement(joint, 'mimic')
            mimic.attrib = {'joint': self.mimic['joint'],
                            'multiplier': str(self.mimic.get('multiplier', 1.0)),
                            'offset': str(self.mimic.get('offset', 0.0))}
            
        self.joint_xml = "\n".join(utils.prettify(joint).split("\n")[1:])

    def make_transmission_xml(self):
        """
        Generate the tran_xml and hold it by self.tran_xml
        
        
        Notes
        -----------
        mechanicalTransmission: 1
        type: transmission interface/SimpleTransmission
        hardwareInterface: PositionJointInterface        
        """        
        
        tran = Element('transmission')
        tran.attrib = {'name':self.name + '_tran'}
        
        joint_type = SubElement(tran, 'type')
        joint_type.text = 'transmission_interface/SimpleTransmission'
        
        joint = SubElement(tran, 'joint')
        joint.attrib = {'name':self.name}
        hardwareInterface_joint = SubElement(joint, 'hardwareInterface')
        hardwareInterface_joint.text = 'hardware_interface/EffortJointInterface'
        
        actuator = SubElement(tran, 'actuator')
        actuator.attrib = {'name':self.name + '_actr'}
        hardwareInterface_actr = SubElement(actuator, 'hardwareInterface')
        hardwareInterface_actr.text = 'hardware_interface/EffortJointInterface'
        mechanicalReduction = SubElement(actuator, 'mechanicalReduction')
        mechanicalReduction.text = '1'
        
        self.tran_xml = "\n".join(utils.prettify(tran).split("\n")[1:])


def make_joints_dict(root, msg, motion_links=None):
    """
    joints_dict holds parent, axis and xyz informatino of the joints
    
    
    Parameters
    ----------
    root: adsk.fusion.Design.cast(product)
        Root component
    msg: str
        Tell the status
        
    Returns
    ----------
    joints_dict: 
        {name: {type, axis, upper_limit, lower_limit, parent, child, xyz}}
    msg: str
        Tell the status
    """

    joint_type_list = [
    'fixed', 'revolute', 'prismatic', 'Cylinderical',
    'PinSlot', 'Planner', 'Ball']  # these are the names in urdf

    joints_dict = {}
    fusion_joint_by_token = {}

    def relative_rpy(parent_occurrence, child_occurrence):
        """把 Fusion 父子 occurrence 的相对旋转转换为 URDF roll-pitch-yaw。"""
        try:
            pm = parent_occurrence.transform.asArray()
            cm = child_occurrence.transform.asArray()
            # Fusion 矩阵按行读取旋转块；父旋转正交，因此逆矩阵等于转置。
            pr = [[pm[0], pm[1], pm[2]], [pm[4], pm[5], pm[6]], [pm[8], pm[9], pm[10]]]
            cr = [[cm[0], cm[1], cm[2]], [cm[4], cm[5], cm[6]], [cm[8], cm[9], cm[10]]]
            rr = [[sum(pr[k][i] * cr[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
            pitch = math.asin(max(-1.0, min(1.0, -rr[2][0])))
            if abs(math.cos(pitch)) > 1e-8:
                roll = math.atan2(rr[2][1], rr[2][2])
                yaw = math.atan2(rr[1][0], rr[0][0])
            else:
                roll = 0.0
                yaw = math.atan2(-rr[0][1], rr[1][1])
            return [round(roll, 6), round(pitch, 6), round(yaw, 6)]
        except Exception:
            return [0.0, 0.0, 0.0]

    # 同时读取普通 Joint 和 AsBuiltJoint；原版只读 root.joints，会漏掉固定关系。
    joints = []
    seen_tokens = set()
    for collection_name in ('joints', 'asBuiltJoints'):
        try:
            collection = getattr(root, collection_name)
            for item in collection:
                token = getattr(item, 'entityToken', None) or str(id(item))
                if token not in seen_tokens:
                    seen_tokens.add(token)
                    joints.append(item)
        except Exception:
            # 兼容没有 asBuiltJoints 属性的 Fusion 版本。
            pass

    for joint in joints:
        joint_dict = {}
        joint_type = joint_type_list[joint.jointMotion.jointType]
        joint_dict['type'] = joint_type
        
        # swhich by the type of the joint
        joint_dict['axis'] = [0, 0, 0]
        joint_dict['upper_limit'] = 0.0
        joint_dict['lower_limit'] = 0.0
        joint_dict['rpy'] = relative_rpy(joint.occurrenceTwo, joint.occurrenceOne)
        joint_dict['joint_origin'] = None
        
        # support  "Revolute", "Rigid" and "Slider"
        if joint_type == 'revolute':
            joint_dict['axis'] = [round(i, 6) for i in \
                joint.jointMotion.rotationAxisVector.asArray()] ## In Fusion, exported axis is normalized.
            max_enabled = joint.jointMotion.rotationLimits.isMaximumValueEnabled
            min_enabled = joint.jointMotion.rotationLimits.isMinimumValueEnabled            
            if max_enabled and min_enabled:  
                joint_dict['upper_limit'] = round(joint.jointMotion.rotationLimits.maximumValue, 6)
                joint_dict['lower_limit'] = round(joint.jointMotion.rotationLimits.minimumValue, 6)
            elif max_enabled and not min_enabled:
                msg = joint.name + 'is not set its lower limit. Please set it and try again.'
                break
            elif not max_enabled and min_enabled:
                msg = joint.name + 'is not set its upper limit. Please set it and try again.'
                break
            else:  # if there is no angle limit
                joint_dict['type'] = 'continuous'
                
        elif joint_type == 'prismatic':
            joint_dict['axis'] = [round(i, 6) for i in \
                joint.jointMotion.slideDirectionVector.asArray()]  # Also normalized
            max_enabled = joint.jointMotion.slideLimits.isMaximumValueEnabled
            min_enabled = joint.jointMotion.slideLimits.isMinimumValueEnabled            
            if max_enabled and min_enabled:  
                joint_dict['upper_limit'] = round(joint.jointMotion.slideLimits.maximumValue/100, 6)
                joint_dict['lower_limit'] = round(joint.jointMotion.slideLimits.minimumValue/100, 6)
            elif max_enabled and not min_enabled:
                msg = joint.name + 'is not set its lower limit. Please set it and try again.'
                break
            elif not max_enabled and min_enabled:
                msg = joint.name + 'is not set its upper limit. Please set it and try again.'
                break
        elif joint_type == 'fixed':
            pass
        
        if joint.occurrenceTwo.component.name == utils.root_component_name():
            joint_dict['parent'] = 'base_link'
        else:
            joint_dict['parent'] = re.sub('[ :()]', '_', joint.occurrenceTwo.name)
        joint_dict['child'] = re.sub('[ :()]', '_', joint.occurrenceOne.name)
        
        
        # URDF 的 joint frame 必须放在 child link 的装配原点。
        # Fusion 的 geometryOrOriginTwo 是“选取的关节几何点”，它可以与
        # child component 的原点相差很远（夹爪就是这种情况）。直接使用它
        # 会让整个 link 偏移。这里统一使用父、子 occurrence 原点的相对变换。
        try:
            child_world = joint.occurrenceOne.transform.translation.asArray()
            parent_world = joint.occurrenceTwo.transform.translation.asArray()
            parent_matrix = joint.occurrenceTwo.transform.asArray()
            delta = [child_world[i] - parent_world[i] for i in range(3)]

            # Fusion 的旋转矩阵按行读取；R_parent^T * delta 把世界位移
            # 转到 parent link 坐标系。单位从 cm 转成 URDF 使用的 m。
            local = [
                parent_matrix[0] * delta[0] + parent_matrix[4] * delta[1] + parent_matrix[8] * delta[2],
                parent_matrix[1] * delta[0] + parent_matrix[5] * delta[1] + parent_matrix[9] * delta[2],
                parent_matrix[2] * delta[0] + parent_matrix[6] * delta[1] + parent_matrix[10] * delta[2],
            ]
            joint_dict['joint_origin'] = [round(value / 100.0, 6) for value in local]
            # 惯量中心仍然以装配世界坐标计算，不能复用相对 joint origin。
            joint_dict['child_world_xyz'] = [round(value / 100.0, 6) for value in child_world]
            joint_dict['xyz'] = joint_dict['joint_origin']
        except Exception:
            msg = joint.name + " doesn't have a readable parent/child occurrence transform."
            break
        
        joints_dict[joint.name] = joint_dict
        token = getattr(joint, 'entityToken', None)
        if token:
            fusion_joint_by_token[token] = joint.name

    # Fusion 的 MotionLink 表示两个关节之间的运动耦合。
    # URDF 用 mimic 表示同一关系：jointTwo 跟随 jointOne。
    if motion_links is None:
        try:
            motion_links = list(root.motionLinks)
        except Exception:
            # 某些 Fusion 版本把运动链接挂在 design，而不是 rootComponent；
            # 当前导出入口若未提供该集合，保持普通关节导出兼容性。
            motion_links = []
    else:
        try:
            motion_links = list(motion_links)
        except Exception:
            motion_links = []

    def motion_link_endpoint(link, *names):
        for name in names:
            try:
                value = getattr(link, name)
                if value is not None:
                    return value
            except Exception:
                pass
        return None

    def resolve_fusion_joint(value):
        if value is None:
            return None
        token = getattr(value, 'entityToken', None)
        if token in fusion_joint_by_token:
            return fusion_joint_by_token[token]
        name = getattr(value, 'name', None)
        if name in joints_dict:
            return name
        return None

    for motion_link in motion_links:
        source = motion_link_endpoint(
            motion_link, 'jointOne', 'joint1', 'firstJoint', 'sourceJoint'
        )
        target = motion_link_endpoint(
            motion_link, 'jointTwo', 'joint2', 'secondJoint', 'targetJoint'
        )
        source_name = resolve_fusion_joint(source)
        target_name = resolve_fusion_joint(target)
        if not source_name or not target_name or target_name == source_name:
            continue
        try:
            multiplier = float(
                motion_link_endpoint(motion_link, 'ratio', 'linkRatio', 'motionRatio')
            )
        except Exception:
            multiplier = 1.0
        joints_dict[target_name]['mimic'] = {
            'joint': source_name,
            'multiplier': round(multiplier, 6),
            'offset': 0.0,
        }
    return joints_dict, msg
