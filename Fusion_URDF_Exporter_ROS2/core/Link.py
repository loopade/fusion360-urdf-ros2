# -*- coding: utf-8 -*-
"""
Created on Sun May 12 20:11:28 2019

@author: syuntoku
"""

import adsk, re
from xml.etree.ElementTree import Element, SubElement
from ..utils import utils

class Link:

    def __init__(self, name, xyz, center_of_mass, repo, mass, inertia_tensor, material='silver'):
        """
        Parameters
        ----------
        name: str
            name of the link
        xyz: [x, y, z]
            coordinate for the visual and collision
        center_of_mass: [x, y, z]
            coordinate for the center of mass
        link_xml: str
            generated xml describing about the link
        repo: str
            the name of the repository to save the xml file
        mass: float
            mass of the link
        inertia_tensor: [ixx, iyy, izz, ixy, iyz, ixz]
            tensor of the inertia
        material: str
            name of the material defined in materials.xacro
        """
        self.name = name
        # xyz for visual
        # 保留 link 坐标供 Write.py 计算 joint origin；生成网格标签时单独使用局部零点。
        self.xyz = [-_ for _ in xyz]
        # xyz for center of mass
        self.center_of_mass = center_of_mass
        self.link_xml = None
        self.repo = repo
        self.pkg_name = repo.split('/')[0]
        self.remain_repo_addr = repo[len(self.pkg_name):]
        self.mass = mass
        self.inertia_tensor = inertia_tensor
        # 材质名来自 Appearance.make_appearance_dict，未指定时沿用旧的 silver。
        self.material = material
        
    def make_link_xml(self):
        """
        Generate the link_xml and hold it by self.link_xml
        """
        
        link = Element('link')
        link.attrib = {'name':self.name}
        
        #inertial
        inertial = SubElement(link, 'inertial')
        origin_i = SubElement(inertial, 'origin')
        origin_i.attrib = {'xyz':' '.join([str(_) for _ in self.center_of_mass]), 'rpy':'0 0 0'}       
        mass = SubElement(inertial, 'mass')
        mass.attrib = {'value':str(self.mass)}
        inertia = SubElement(inertial, 'inertia')
        inertia.attrib = \
            {'ixx':str(self.inertia_tensor[0]), 'iyy':str(self.inertia_tensor[1]),\
            'izz':str(self.inertia_tensor[2]), 'ixy':str(self.inertia_tensor[3]),\
            'iyz':str(self.inertia_tensor[4]), 'ixz':str(self.inertia_tensor[5])}        
        
        # visual
        visual = SubElement(link, 'visual')
        origin_v = SubElement(visual, 'origin')
        # STL 已经是 occurrence 局部坐标，visual 不再叠加全局位移。
        origin_v.attrib = {'xyz':'0 0 0', 'rpy':'0 0 0'}
        geometry_v = SubElement(visual, 'geometry')
        mesh_v = SubElement(geometry_v, 'mesh')
        mesh_v.attrib = {'filename':'file://' + '$(find %s)' % self.pkg_name + self.remain_repo_addr + self.name + '.stl','scale':'0.001 0.001 0.001'}
        material = SubElement(visual, 'material')
        material.attrib = {'name': self.material}
        
        # collision
        collision = SubElement(link, 'collision')
        origin_c = SubElement(collision, 'origin')
        origin_c.attrib = {'xyz':'0 0 0', 'rpy':'0 0 0'}
        geometry_c = SubElement(collision, 'geometry')
        mesh_c = SubElement(geometry_c, 'mesh')
        mesh_c.attrib = {'filename':'file://' + '$(find %s)' % self.pkg_name + self.remain_repo_addr + self.name + '.stl','scale':'0.001 0.001 0.001'}

        # print("\n".join(utils.prettify(link).split("\n")[1:]))
        self.link_xml = "\n".join(utils.prettify(link).split("\n")[1:])


def make_inertial_dict(root, msg):
    """      
    Parameters
    ----------
    root: adsk.fusion.Design.cast(product)
        Root component
    msg: str
        Tell the status
        
    Returns
    ----------
    inertial_dict: {name:{mass, inertia, center_of_mass}}
    
    msg: str
        Tell the status
    """
    utils.set_reference_base(root)
    # 根装配的全部 occurrence（含嵌套子装配）。
    allOccs = root.allOccurrences
    inertial_dict = {}
    
    for occs in allOccs:
        # 空壳 occurrence（子装配容器本身）没有实体，不生成 link。
        try:
            if occs.bRepBodies.count == 0:
                continue
        except Exception:
            pass
        occs_dict = {}
        prop = occs.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy)
        
        occs_dict['name'] = utils.link_name_of(occs)

        mass = prop.mass  # kg
        occs_dict['mass'] = mass
        # getPhysicalProperties 返回的是根装配坐标系量；URDF 的 link 原点统一在
        # base_link 坐标系，所以质心和惯量都要先转到该坐标系。
        center_of_mass = [v / 100.0 for v in
                          utils.point_to_base(prop.centerOfMass.asArray(), root)]
        occs_dict['center_of_mass'] = center_of_mass

        # https://help.autodesk.com/view/fusion360/ENU/?guid=GUID-ce341ee6-4490-11e5-b25b-f8b156d7cd97
        (_, xx, yy, zz, xy, yz, xz) = prop.getXYZMomentsOfInertia()
        moment_inertia = [_ / 10000.0 for _ in [xx, yy, zz, xy, yz, xz]] ## kg / cm^2 -> kg/m^2
        moment_inertia = utils.inertia_to_base(moment_inertia, root)
        occs_dict['inertia'] = utils.origin2center_of_mass(moment_inertia, center_of_mass, mass)
        
        inertial_dict[utils.link_name_of(occs)] = occs_dict

    return inertial_dict, msg
