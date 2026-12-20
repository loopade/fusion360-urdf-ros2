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
        self.mimic = mimic  # {'joint': str, 'multiplier': float, 'offset': float} 或 None
        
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
            mimic.attrib = {'joint': str(self.mimic['joint']),
                            'multiplier': str(self.mimic['multiplier']),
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
    motion_links: adsk.core.ObjectCollection
        装配里的 Motion Link 集合；按其 valueOne/valueTwo（传动比）与
        isReversed（方向）生成 mimic，优先于 ``*_slave`` 命名约定。
        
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

    utils.set_reference_base(root)

    joints_dict = {}
    # joint 名 -> entityToken，供后面把 Motion Link 的两端解析回 joint 名。
    joint_token = {}

    # 关节可能定义在任何子装配组件里（例如嵌套云台的 joint_6），不能只读 root.joints。
    root_occurrences = list(root.allOccurrences)
    root_occ_by_path = {}
    for occ in root_occurrences:
        try:
            root_occ_by_path[occ.fullPathName] = occ
        except Exception:
            root_occ_by_path[occ.name] = occ
    design = getattr(root, 'parentDesign', None) or adsk.core.Application.get().activeProduct
    try:
        all_components = list(design.allComponents)
    except Exception:
        all_components = [root]

    def resolve_root_occurrence(joint_occurrence, owner_component):
        """把关节两端的 occurrence 统一映射回根装配上下文。

        嵌套组件里的 joint.occurrenceOne 的 fullPathName 只含组件内路径
        （如 `astra支架:1`），必须补上该组件在根装配中的路径前缀才能和
        root.allOccurrences 对上；顶层关节不需要前缀。"""
        try:
            local_path = joint_occurrence.fullPathName
        except Exception:
            local_path = joint_occurrence.name
        owner_occ = utils.root_occurrence_of_component(root, owner_component)
        if owner_occ is not None:
            try:
                prefix = owner_occ.fullPathName
            except Exception:
                prefix = owner_occ.name
            if prefix and local_path != prefix:
                full_path = prefix + '+' + local_path
                if full_path in root_occ_by_path:
                    return root_occ_by_path[full_path]
        if local_path in root_occ_by_path:
            return root_occ_by_path[local_path]
        # 退化情况：按路径后缀匹配，宁愿报错也不要静默用错 occurrence。
        matches = [o for o in root_occurrences
                   if getattr(o, 'fullPathName', o.name).endswith('+' + local_path)]
        if len(matches) == 1:
            return matches[0]
        raise RuntimeError('找不到关节 %s 的根装配 occurrence：%s' % (
            getattr(joint_occurrence, 'name', '?'), local_path))

    def world_translation(occurrence):
        """世界矩阵里的平移部分，单位 cm。"""
        m = utils.world_matrix(occurrence)
        return [m[3], m[7], m[11]]

    def rpy_from_matrix(m):
        """把 Fusion 归一化后的 4x4 矩阵里的旋转块转成 URDF roll-pitch-yaw。"""
        try:
            rr = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]

            def matrix_of(rpy):
                r_, p_, y_ = rpy
                cr_, sr_ = math.cos(r_), math.sin(r_)
                cp_, sp_ = math.cos(p_), math.sin(p_)
                cy_, sy_ = math.cos(y_), math.sin(y_)
                return [[cy_ * cp_, cy_ * sp_ * sr_ - sy_ * cr_, cy_ * sp_ * cr_ + sy_ * sr_],
                        [sy_ * cp_, sy_ * sp_ * sr_ + cy_ * cr_, sy_ * sp_ * cr_ - cy_ * sr_],
                        [-sp_, cp_ * sr_, cp_ * cr_]]

            def residual(cand):
                cand_m = matrix_of(cand)
                return sum((cand_m[i][j] - rr[i][j]) ** 2 for i in range(3) for j in range(3))

            pitch = math.asin(max(-1.0, min(1.0, -rr[2][0])))
            # 常规 ZYX 分解。pitch=±90° 时 roll 与 yaw 不唯一，atan2 会把矩阵里的
            # 1e-15 级噪声放大成任意角（例如把 Ry(-90) 解成 (-88.7, -90, -88.2)），
            # 所以同时给一个 roll=0 的退化候选，取重建误差更小的那个。
            cands = []
            if abs(math.cos(pitch)) > 1e-9:
                cands.append([math.atan2(rr[2][1], rr[2][2]), pitch, math.atan2(rr[1][0], rr[0][0])])
            cands.append([0.0, pitch, math.atan2(-rr[0][1], rr[1][1])])
            best = min(cands, key=residual)
            return [round(best[0], 6), round(best[1], 6), round(best[2], 6)]
        except Exception:
            return [0.0, 0.0, 0.0]

    def relative_rpy(parent_occurrence, child_occurrence):
        """父子 occurrence 的相对旋转（URDF 关节 rpy）。"""
        pm = utils.world_matrix(parent_occurrence)
        cm = utils.world_matrix(child_occurrence)
        pr = [[pm[0], pm[1], pm[2]], [pm[4], pm[5], pm[6]], [pm[8], pm[9], pm[10]]]
        cr = [[cm[0], cm[1], cm[2]], [cm[4], cm[5], cm[6]], [cm[8], cm[9], cm[10]]]
        rr = [[sum(pr[k][i] * cr[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        return rpy_from_matrix([rr[0][0], rr[0][1], rr[0][2], 0,
                                rr[1][0], rr[1][1], rr[1][2], 0,
                                rr[2][0], rr[2][1], rr[2][2], 0, 0, 0, 0, 1])

    def axis_in_child(world_axis, child_occurrence):
        """Fusion 给的是模型空间方向，URDF 的 <axis> 要写在子连杆坐标系里。"""
        try:
            a = utils.world_matrix(child_occurrence)
            R = [[a[0], a[1], a[2]], [a[4], a[5], a[6]], [a[8], a[9], a[10]]]
            local = [sum(R[k][i] * world_axis[k] for k in range(3)) for i in range(3)]
            norm = math.sqrt(sum(v * v for v in local)) or 1.0
            return [v / norm for v in local]
        except Exception:
            return list(world_axis)

    def axis_to_root(world_axis, owner_component):
        """把关节轴从所属组件/根装配坐标系转到 base_link 坐标系。

        Fusion 给的 rotationAxisVector 对根关节是根装配坐标，对嵌套关节是所属
        子装配坐标；而 URDF 的 base_link 自身可能带旋转，因此最后还要抵消它。"""
        axis = list(world_axis)
        owner_occ = utils.root_occurrence_of_component(root, owner_component)
        if owner_occ is not None:
            try:
                # 这里必须用原始 transform：owner 在根装配坐标系下的旋转，
                # 随后统一由 vector_to_base 抵消 base_link 自身的旋转。
                a = owner_occ.transform.asArray()
                R = [[a[0], a[1], a[2]], [a[4], a[5], a[6]], [a[8], a[9], a[10]]]
                axis = [sum(R[i][j] * axis[j] for j in range(3)) for i in range(3)]
            except Exception:
                pass
        return utils.vector_to_base(axis, root)

    # 同时读取普通 Joint 和 AsBuiltJoint；关节可能挂在任意子装配组件下。
    joints = []
    seen_tokens = set()
    for component in all_components:
        for collection_name in ('joints', 'asBuiltJoints'):
            try:
                collection = getattr(component, collection_name)
            except Exception:
                continue
            for item in collection:
                token = getattr(item, 'entityToken', None) or str(id(item))
                if token not in seen_tokens:
                    seen_tokens.add(token)
                    joints.append((item, component))

    for joint, owner_component in joints:
        occ_one = resolve_root_occurrence(joint.occurrenceOne, owner_component)
        occ_two = resolve_root_occurrence(joint.occurrenceTwo, owner_component)
        joint_dict = {}
        joint_type = joint_type_list[joint.jointMotion.jointType]
        joint_dict['type'] = joint_type
        
        # swhich by the type of the joint
        joint_dict['axis'] = [0, 0, 0]
        joint_dict['axis_world'] = None
        joint_dict['mimic'] = None
        joint_dict['upper_limit'] = 0.0
        joint_dict['lower_limit'] = 0.0
        joint_dict['rpy'] = relative_rpy(occ_two, occ_one)
        # 子 link 在 base_link 坐标系下的姿态，供 Write.py 把世界系质心写回 link 局部系。
        joint_dict['rpy_world'] = rpy_from_matrix(utils.world_matrix(occ_one))
        joint_dict['joint_origin'] = None
        
        # support  "Revolute", "Rigid" and "Slider"
        if joint_type == 'revolute':
            world_axis = axis_to_root(joint.jointMotion.rotationAxisVector.asArray(), owner_component)
            joint_dict['axis_world'] = [round(i, 6) for i in world_axis]
            joint_dict['axis'] = [round(i, 6) for i in axis_in_child(world_axis, occ_one)] ## In Fusion, exported axis is normalized.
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
            world_axis = axis_to_root(joint.jointMotion.slideDirectionVector.asArray(), owner_component)
            joint_dict['axis_world'] = [round(i, 6) for i in world_axis]
            joint_dict['axis'] = [round(i, 6) for i in axis_in_child(world_axis, occ_one)]  # Also normalized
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
        
        joint_dict['parent'] = utils.link_name_of(occ_two)
        joint_dict['child'] = utils.link_name_of(occ_one)
        
        
        #There seem to be a problem with geometryOrOriginTwo. To calcualte the correct orogin of the generated stl files following approach was used.
        #https://forums.autodesk.com/t5/fusion-360-api-and-scripts/difference-of-geometryororiginone-and-geometryororiginonetwo/m-p/9837767
        #Thanks to Masaki Yamamoto!
        
        # Coordinate transformation by matrix
        # M: 4x4 transformation matrix
        # a: 3D vector
        def trans(M, a):
            ex = [M[0],M[4],M[8]]
            ey = [M[1],M[5],M[9]]
            ez = [M[2],M[6],M[10]]
            oo = [M[3],M[7],M[11]]
            b = [0, 0, 0]
            for i in range(3):
                b[i] = a[0]*ex[i]+a[1]*ey[i]+a[2]*ez[i]+oo[i]
            return(b)


        # Returns True if two arrays are element-wise equal within a tolerance
        def allclose(v1, v2, tol=1e-6):
            return( max([abs(a-b) for a,b in zip(v1, v2)]) < tol )

        try:
            xyz_from_one_to_joint = joint.geometryOrOriginOne.origin.asArray() # Relative Joint pos
            xyz_from_two_to_joint = joint.geometryOrOriginTwo.origin.asArray() # Relative Joint pos
            xyz_of_one            = world_translation(occ_one) # Link origin
            xyz_of_two            = world_translation(occ_two) # Link origin
            M_two = utils.world_matrix(occ_two) # Matrix as a 16 element array.

        # Compose joint position
            case1 = allclose(xyz_from_two_to_joint, xyz_from_one_to_joint)
            case2 = allclose(xyz_from_two_to_joint, xyz_of_one)
            if case1 or case2:
                xyz_of_joint = xyz_from_two_to_joint
            else:
                xyz_of_joint = trans(M_two, xyz_from_two_to_joint)


            joint_dict['xyz'] = [round(i / 100.0, 6) for i in xyz_of_joint]  # converted to meter

        except:
            try:
                if type(joint.geometryOrOriginTwo)==adsk.fusion.JointOrigin:
                    data = joint.geometryOrOriginTwo.geometry.origin.asArray()
                else:
                    data = joint.geometryOrOriginTwo.origin.asArray()
                joint_dict['xyz'] = [round(i / 100.0, 6) for i in data]  # converted to meter
            except:
                # AsBuiltJoint 没有 geometryOrOriginOne/Two。
                # 刚性 As-Built 不需要运动轴，使用子组件装配变换的位置作为固定关节原点。
                try:
                    if joint.jointMotion.jointType != joint_type_list.index('fixed'):
                        msg = (joint.name + " is an AsBuiltJoint with unsupported motion type; "
                               "convert it to a normal Joint before exporting.")
                        break
                    data = world_translation(occ_one)
                    joint_dict['xyz'] = [round(i / 100.0, 6) for i in data]
                except Exception:
                    msg = (joint.name + " doesn't have a readable joint origin. "
                           "Please recreate it as a normal Joint and run again.")
                    break

        # Fusion 的 occurrence 变换是装配中的绝对位置，直接保存 child 的绝对坐标。
        # Link.py 会为内部 link 坐标取负，Write.py 再计算 parent_xyz - child_xyz，
        # 最终得到 URDF 需要的 child - parent 相对位移。
        # 这也统一修复普通 Joint 与 AsBuiltJoint 的坐标差异。
        try:
            child_world = world_translation(occ_one)
            joint_dict['xyz'] = [round(value / 100.0, 6) for value in child_world]
        except Exception:
            msg = joint.name + " doesn't have a readable occurrence transform."
            break

        # URDF 的 link 原点必须与 STL 的坐标系一致。STL 由 occurrence 本地坐标导出，
        # 所以这里用 child occurrence 的原点，而不是 joint origin（约束点，可能落在
        # 构件上任意位置）。用 joint origin 会让每段 link 相对自己的 mesh 错位。
        try:
            joint_world = world_translation(occ_one)
            parent_world = world_translation(occ_two)
            matrix = utils.world_matrix(occ_two)
            delta = [joint_world[i] - parent_world[i] for i in range(3)]
            # Fusion 矩阵的旋转块按列存储，转置后把世界向量转换到父坐标系。
            local = [
                matrix[0] * delta[0] + matrix[4] * delta[1] + matrix[8] * delta[2],
                matrix[1] * delta[0] + matrix[5] * delta[1] + matrix[9] * delta[2],
                matrix[2] * delta[0] + matrix[6] * delta[1] + matrix[10] * delta[2],
            ]
            joint_dict['joint_origin'] = [round(value / 100.0, 6) for value in local]
        except Exception:
            # AsBuiltJoint 没有关节原点，用父子 occurrence 的相对位置作为固定原点。
            try:
                child_world = world_translation(occ_one)
                parent_world = world_translation(occ_two)
                matrix = utils.world_matrix(occ_two)
                delta = [child_world[i] - parent_world[i] for i in range(3)]
                local = [
                    matrix[0] * delta[0] + matrix[4] * delta[1] + matrix[8] * delta[2],
                    matrix[1] * delta[0] + matrix[5] * delta[1] + matrix[9] * delta[2],
                    matrix[2] * delta[0] + matrix[6] * delta[1] + matrix[10] * delta[2],
                ]
                joint_dict['joint_origin'] = [round(value / 100.0, 6) for value in local]
            except Exception:
                msg = joint.name + " doesn't have a readable joint origin."
                break
        
        joints_dict[joint.name] = joint_dict
        joint_token[joint.name] = getattr(joint, 'entityToken', None)

    # 机械耦合（URDF <mimic>）。两条来源按权威性排序：
    #   1. Fusion Motion Link：装配里显式声明的传动关系
    #      （jointOne 转 valueOne 时 jointTwo 转 valueTwo，isReversed 翻转方向）。
    #      倍率幅值 = |valueTwo / valueOne|；方向再折算到两关节在 URDF 里的轴：
    #      轴同向时 URDF 必须取负，反向取正。
    #   2. ``*_slave`` 命名约定：没有 Motion Link 时按 1:1 反向兜底（同样折算轴方向）。
    # 第 1 条不能被第 2 条覆盖：旧实现先给 ``_slave`` 写默认 ±1，再用
    # ``if mimic: continue`` 跳过 Motion Link，把 360°:270° 齿轮导成了 1:1。
    if motion_links is None:
        try:
            motion_links = list(root.motionLinks)
        except Exception:
            # 某些 Fusion 版本把运动链接挂在 design 而不是 rootComponent。
            motion_links = []
    else:
        try:
            motion_links = list(motion_links)
        except Exception:
            motion_links = []

    joint_name_by_token = {}
    for name in joints_dict:
        token = joint_token.get(name)
        if token:
            joint_name_by_token[token] = name

    def _endpoint(obj, *names):
        for attr in names:
            try:
                value = getattr(obj, attr)
                if value is not None:
                    return value
            except Exception:
                pass
        return None

    def _resolve(value):
        if value is None:
            return None
        token = getattr(value, 'entityToken', None)
        if token in joint_name_by_token:
            return joint_name_by_token[token]
        name = getattr(value, 'name', None)
        return name if name in joints_dict else None

    def _same_axis(target_name, source_name):
        """两轴世界方向同向返回 +1，反向返回 -1，轴缺失返回 None。"""
        aw = joints_dict[target_name].get('axis_world')
        mw = joints_dict[source_name].get('axis_world')
        if not aw or not mw:
            return None
        dot = sum(a * b for a, b in zip(aw, mw))
        if abs(dot) < 0.999:
            print('[warn] %s 与 %s 的轴不平行（点积 %.3f），按同向处理，请核对' % (
                target_name, source_name, dot))
        return 1.0 if dot >= 0 else -1.0

    for motion_link in motion_links:
        if getattr(motion_link, 'isSuppressed', False):
            continue
        source = _endpoint(motion_link, 'jointOne', 'joint1', 'firstJoint', 'sourceJoint')
        target = _endpoint(motion_link, 'jointTwo', 'joint2', 'secondJoint', 'targetJoint')
        source_name, target_name = _resolve(source), _resolve(target)
        if not source_name or not target_name or target_name == source_name:
            continue
        try:
            v_one = float(motion_link.valueOne.value)
            v_two = float(motion_link.valueTwo.value)
            if abs(v_one) < 1e-12:
                raise ValueError('valueOne 为 0')
            ratio = abs(v_two / v_one)
        except Exception as exc:
            print('[warn] Motion Link %s 读不到 valueOne/valueTwo（%s），按 1:1 处理' % (
                getattr(motion_link, 'name', '?'), exc))
            ratio = 1.0
        same = _same_axis(target_name, source_name)
        if same is None:
            same = 1.0
            print('[warn] Motion Link %s 的关节缺少世界轴，按同向处理，请核对' % (
                getattr(motion_link, 'name', '?')))
        direction = -1.0 if getattr(motion_link, 'isReversed', False) else 1.0
        multiplier = round(ratio * same * direction, 6)
        joints_dict[target_name]['mimic'] = {
            'joint': source_name,
            'multiplier': multiplier,
            'offset': 0.0,
        }
        print('[info] Motion Link %s: %s 跟随 %s，倍率 %.6f'
              '（valueTwo/valueOne=%.6f，isReversed=%s）'
              % (getattr(motion_link, 'name', '?'), target_name, source_name,
                 multiplier, ratio, getattr(motion_link, 'isReversed', None)))

    # 只有未被 Motion Link 覆盖的从动关节才用 ``*_slave`` 命名约定 1:1 反向兜底。
    for name in list(joints_dict):
        jd = joints_dict[name]
        if not name.endswith('_slave') or jd.get('mimic'):
            continue
        master = name[:-len('_slave')]
        if master not in joints_dict:
            continue
        same = _same_axis(name, master)
        if same is None:
            continue
        jd['mimic'] = {'joint': master, 'multiplier': -same, 'offset': 0.0}

    return joints_dict, msg
