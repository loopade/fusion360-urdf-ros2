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


def link_name_aliases():
    """Fusion component name -> URDF link name.

    Set FUSION_URDF_LINK_ALIASES to a JSON object, e.g.
    '{"底盘":"base_link","base_link":"arm_base_link"}'.
    """
    raw = os.environ.get('FUSION_URDF_LINK_ALIASES', '')
    if raw:
        try:
            import json
            data = json.loads(raw)
            if isinstance(data, dict):
                return data
        except (ValueError, TypeError):
            pass
    return {}


def urdf_link_name(component_name, occurrence_name):
    """Stable URDF link name for a Fusion occurrence.

    Precedence: explicit alias > root component (base_link) > sanitized
    occurrence name. Keeping this in one place makes link, joint and STL
    names consistent.
    """
    aliases = link_name_aliases()
    if component_name in aliases:
        return aliases[component_name]
    if component_name == root_component_name():
        return 'base_link'
    return re.sub('[ :()]', '_', occurrence_name)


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
    # export the occurrence one by one in the component to a specified file
    for component in components:
        allOccus = component.allOccurrences
        for occ in allOccus:
            if 'old_component' not in occ.component.name:
                try:
                    # URDF 的 link 使用 occurrence 名称（例如 _1、_2），
                    # 因此 STL 也必须按 occurrence 命名，不能按共享 Component 命名。
                    occurrence_name = urdf_link_name(occ.component.name, occ.name)
                    print(occurrence_name)
                    fileName = scriptDir + "/" + occurrence_name
                    # create stl exportOptions
                    stlExportOptions = exportMgr.createSTLExportOptions(occ, fileName)
                    stlExportOptions.sendToPrintUtility = False
                    stlExportOptions.isBinaryFormat = True
                    # options are .MeshRefinementLow .MeshRefinementMedium .MeshRefinementHigh
                    stlExportOptions.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementLow
                    exportMgr.execute(stlExportOptions)
                except:
                    print('Component ' + occ.component.name + 'has something wrong.')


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
