# -*- coding: utf-8 -*-
"""
Created on Sun May 12 19:15:34 2019

@author: syuntoku
"""

import adsk, adsk.core, adsk.fusion
import os, os.path, re
from xml.etree import ElementTree
from xml.dom import minidom
from shutil import copytree
import fileinput
import sys

def root_component_name():
    """Return the Fusion component name that maps to URDF base_link."""
    return os.environ.get('FUSION_URDF_ROOT_COMPONENT', 'base_link')


def sanitize_occ_name(name):
    """ occurrence 名/路径 -> URDF link 名；`+` 是嵌套装配路径分隔符。 """
    return re.sub(r'[ :()+]', '_', name)


def link_name_of(occ):
    """统一生成 link 名。顶层 occurrence 的名字保持不变；嵌套 occurrence 用
    fullPathName（如 `astra云台:1+云台底座:1`）区分，避免不同子装配里的同名
    零件互相覆盖。"""
    try:
        path = occ.fullPathName
    except Exception:
        path = occ.name
    if '+' not in path and occ.component.name == root_component_name():
        return 'base_link'
    return sanitize_occ_name(path)


# URDF 的 base_link 坐标系固定为单位阵，但 Fusion 里 base_link occurrence 自身
# 可能带旋转/平移（用户重新整理装配时会发生）。所有 occurrence 的 transform
# 都要先左乘 base_link 变换的逆，才能和 URDF 的根坐标系对齐。
_REFERENCE_BASE = {}


def set_reference_base(root):
    """缓存当前装配的 base_link occurrence 变换，供 world_matrix 归一化。"""
    key = getattr(root, 'entityToken', None) or str(id(root))
    if key in _REFERENCE_BASE:
        return
    base = None
    for occ in root.allOccurrences:
        if occ.component.name == root_component_name():
            base = occ
            break
    if base is None:
        _REFERENCE_BASE[key] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        return
    try:
        _REFERENCE_BASE[key] = base.transform.asArray()
    except Exception:
        _REFERENCE_BASE[key] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


def point_to_base(p, root):
    """把根装配坐标系里的点（cm）转到 base_link 坐标系。"""
    key = getattr(root, 'entityToken', None) or str(id(root))
    B = _REFERENCE_BASE.get(key)
    if B is None:
        return list(p)
    R = [[B[0], B[1], B[2]], [B[4], B[5], B[6]], [B[8], B[9], B[10]]]
    d = [p[i] - B[3 if i == 0 else 7 if i == 1 else 11] for i in range(3)]
    return [sum(R[k][i] * d[k] for k in range(3)) for i in range(3)]


def inertia_to_base(moment, root):
    """[ixx,iyy,izz,ixy,iyz,ixz] 从根装配坐标系转到 base_link 坐标系。"""
    key = getattr(root, 'entityToken', None) or str(id(root))
    B = _REFERENCE_BASE.get(key)
    if B is None:
        return list(moment)
    R = [[B[0], B[1], B[2]], [B[4], B[5], B[6]], [B[8], B[9], B[10]]]
    I = [[moment[0], moment[3], moment[5]],
         [moment[3], moment[1], moment[4]],
         [moment[5], moment[4], moment[2]]]
    # v_base = R^T v_root  =>  I_base = R^T I_root R
    N = [[sum(R[k][i] * sum(I[k][m] * R[m][j] for m in range(3)) for k in range(3))
          for j in range(3)] for i in range(3)]
    return [N[0][0], N[1][1], N[2][2], N[0][1], N[1][2], N[0][2]]


def vector_to_base(v, root):
    """把根装配坐标系里的方向转到 base_link 坐标系（只转旋转，不平移）。"""
    key = getattr(root, 'entityToken', None) or str(id(root))
    B = _REFERENCE_BASE.get(key)
    if B is None:
        return list(v)
    R = [[B[0], B[1], B[2]], [B[4], B[5], B[6]], [B[8], B[9], B[10]]]
    return [sum(R[k][i] * v[k] for k in range(3)) for i in range(3)]


def _to_array(M):
    """Fusion 矩阵 16 数组 -> 4x4 列表（行主序）。"""
    return [[M[4 * i + j] for j in range(4)] for i in range(4)]


def _from_array(A):
    return [A[i][j] for i in range(4) for j in range(4)]


def world_matrix(occ):
    """返回 occurrence 相对于 base_link occurrence 的 4x4 矩阵（cm）。

    必须用 transform2（相对根装配的全局坐标）。transform 对嵌套子装配里的
    occurrence 只给出相对其直接父件的局部坐标：例如两层嵌套的 Astra 相机，
    transform 把它放到 base_link 下方 153 mm，而 transform2 是正确的上方
    109 mm；两者差 90° 旋转 + 33 cm 平移，会让刚性连接的相机与支架错开
    25 cm。顶层 occurrence 的 transform 与 transform2 相同，故改动只影响
    嵌套件。关节上下文里的 occurrence 仍需先映射回 root.allOccurrences。
    """
    try:
        M = occ.transform2.asArray()
    except Exception:
        M = occ.transform.asArray()
    key = None
    try:
        root = occ.component.parentDesign.rootComponent
        key = getattr(root, 'entityToken', None) or str(id(root))
    except Exception:
        pass
    B = _REFERENCE_BASE.get(key)
    if B is None:
        return M
    A, C = _to_array(B), _to_array(M)
    # 刚体变换的逆：R^T 与 -R^T*t
    d = [C[i][3] - A[i][3] for i in range(3)]
    Rrel = [[sum(A[k][i] * C[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    trel = [sum(A[k][i] * d[k] for k in range(3)) for i in range(3)]
    out = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for i in range(3):
        for j in range(3):
            out[i][j] = Rrel[i][j]
        out[i][3] = trel[i]
    return _from_array(out)


def root_occurrence_of_component(root, component):
    """找到某组件在根装配中的 occurrence，用来把嵌套关节的局部路径补成全路径。"""
    for occ in root.allOccurrences:
        if occ.component == component:
            return occ
    for occ in root.allOccurrences:
        if occ.component.name == component.name:
            return occ
    return None


def copy_occs(root):
    """
    duplicate all the components
    """
    def copy_body(allOccs, occs):
        """
        copy the old occs to new component
        """

        bodies = occs.bRepBodies
        transform = adsk.core.Matrix3D.create()

        # Create new components from occs
        # This support even when a component has some occses.

        new_occs = allOccs.addNewComponent(transform)  # this create new occs
        if occs.component.name == 'base_link':
            occs.component.name = 'old_component'
            new_occs.component.name = 'base_link'
        else:
            new_occs.component.name = re.sub('[ :()]', '_', occs.name)
        new_occs = allOccs.item((allOccs.count-1))
        for i in range(bodies.count):
            body = bodies.item(i)
            body.copyToComponent(new_occs)

    allOccs = root.occurrences
    oldOccs = []
    coppy_list = [occs for occs in allOccs]
    for occs in coppy_list:
        if occs.bRepBodies.count > 0:
            copy_body(allOccs, occs)
            oldOccs.append(occs)

    for occs in oldOccs:
        occs.component.name = 'old_component'


def export_stl(design, save_dir, components):
    """
    export stl files into "sace_dir/"


    Parameters
    ----------
    design: adsk.fusion.Design.cast(product)
    save_dir: str
        directory path to save
    components: design.allComponents
    """

    # create a single exportManager instance
    exportMgr = design.exportManager
    # get the script location
    try: os.mkdir(save_dir + '/meshes')
    except: pass
    scriptDir = save_dir + '/meshes'
    # 删除本次导出前的旧 STL，避免旧文件与新的 occurrence 映射混在一起。
    for old_name in os.listdir(scriptDir):
        if old_name.lower().endswith('.stl'):
            try:
                os.remove(os.path.join(scriptDir, old_name))
            except OSError:
                pass
    # 直接遍历根装配的全部 occurrence（含嵌套子装配），每个 occurrence 只导出一次。
    # 旧版按 allComponents x allOccurrences 遍历会把嵌套件重复导出并互相覆盖。
    for occ in design.rootComponent.allOccurrences:
        if 'old_component' in occ.component.name:
            continue
        try:
            if occ.bRepBodies.count == 0:
                continue
            # 文件名必须与 URDF 的 link 名一致，嵌套件用完整路径名区分。
            occurrence_name = link_name_of(occ)
            print(occurrence_name)
            fileName = scriptDir + "/" + occurrence_name
            # create stl exportOptions
            stlExportOptions = exportMgr.createSTLExportOptions(occ, fileName)
            stlExportOptions.sendToPrintUtility = False
            stlExportOptions.isBinaryFormat = True
            # options are .MeshRefinementLow .MeshRefinementMedium .MeshRefinementHigh
            stlExportOptions.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementLow
            exportMgr.execute(stlExportOptions)
        except Exception as e:
            print('Occurrence ' + occ.name + ' has something wrong: ' + str(e)[:120])


def file_dialog(ui):
    """
    display the dialog to save the file
    """
    # Set styles of folder dialog.
    folderDlg = ui.createFolderDialog()
    folderDlg.title = 'Fusion Folder Dialog'

    # Show folder dialog
    dlgResult = folderDlg.showDialog()
    if dlgResult == adsk.core.DialogResults.DialogOK:
        return folderDlg.folder
    return False


def origin2center_of_mass(inertia, center_of_mass, mass):
    """
    convert the moment of the inertia about the world coordinate into
    that about center of mass coordinate


    Parameters
    ----------
    moment of inertia about the world coordinate:  [xx, yy, zz, xy, yz, xz]
    center_of_mass: [x, y, z]


    Returns
    ----------
    moment of inertia about center of mass : [xx, yy, zz, xy, yz, xz]
    """
    x = center_of_mass[0]
    y = center_of_mass[1]
    z = center_of_mass[2]
    translation_matrix = [y**2+z**2, x**2+z**2, x**2+y**2,
                         -x*y, -y*z, -x*z]
    return [ round(i - mass*t, 6) for i, t in zip(inertia, translation_matrix)]


def prettify(elem):
    """
    Return a pretty-printed XML string for the Element.
    Parameters
    ----------
    elem : xml.etree.ElementTree.Element


    Returns
    ----------
    pretified xml : str
    """
    rough_string = ElementTree.tostring(elem, 'utf-8')
    reparsed = minidom.parseString(rough_string)
    return reparsed.toprettyxml(indent="  ")

def create_package(package_name, save_dir, package_dir):
    try: os.mkdir(save_dir + '/launch')
    except: pass

    try: os.mkdir(save_dir + '/urdf')
    except: pass

    try: os.mkdir(save_dir + '/config')
    except: pass

    try: os.mkdir(save_dir + '/' +package_name)
    except: pass
    with open(os.path.join(save_dir, package_name, '__init__.py'), 'w'):
        pass

    try: os.mkdir(save_dir + '/resource')
    except: pass
    with open(os.path.join(save_dir, 'resource', package_name), 'w'):
        pass

    try: os.mkdir(save_dir + '/test')
    except: pass

    copytree(package_dir, save_dir, dirs_exist_ok=True)

def update_setup_py(save_dir, package_name):
    file_name = save_dir + '/setup.py'

    for line in fileinput.input(file_name, inplace=True):
        if "package_name = 'fusion2urdf_ros2'" in line:
            sys.stdout.write("package_name = '" + package_name + "'\n")
        else:
            sys.stdout.write(line)

def update_setup_cfg(save_dir, package_name):
    file_name = save_dir + '/setup.cfg'

    for line in fileinput.input(file_name, inplace=True):
        if "script-dir" in line:
            sys.stdout.write("script-dir=$base/lib/" + package_name + "\n")
        elif "install-scripts" in line:
            sys.stdout.write("install-scripts=$base/lib/" + package_name + "\n")
        else:
            sys.stdout.write(line)

def update_package_xml(save_dir, package_name):
    file_name = save_dir + '/package.xml'

    for line in fileinput.input(file_name, inplace=True):
        if '<name>' in line:
            sys.stdout.write("<name>" + package_name + "</name>\n")
        elif '<description>' in line:
            sys.stdout.write("<description>The " + package_name + " package</description>\n")
        else:
            sys.stdout.write(line)
