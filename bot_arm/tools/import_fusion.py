#!/usr/bin/env python3
"""
Import a Fusion 360 "URDF exporter" package (ROS 1, e.g. ~/Downloads/BOT_URDF.zip)
into this ROS 2 package:

    python3 -I tools/import_fusion.py ~/Downloads/BOT_URDF.zip

  * reads <pkg>/urdf/<name>.xacro (plain URDF apart from the xacro includes),
  * drops the ROS 1 <transmission>/<gazebo> parts and the includes,
  * renames the joints (Fusion's "Revolute 16" etc. have spaces, which are
    painful on the command line) with JOINT_NAMES below,
  * points the meshes at package://bot_arm/meshes/,
  * adds a root link base_footprint on the ground, x = FORWARD (REP 103). In the
    Fusion frame the robot drives along +y (wheel axles are along x; the gate
    and the mast post are on the +y face), so base_link is turned -90 deg about z,
  * replaces CAD masses with MASS_KG where given (inertia scaled to match),
  * writes urdf/bot.urdf and copies the meshes.

Re-run it after every new Fusion export. If Fusion renumbers the joints, fix
JOINT_NAMES (the script stops and lists any joint it does not know).
"""
import math
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

PKG = Path(__file__).resolve().parent.parent

# Fusion joint name -> ROS name. Child links are given for checking.
JOINT_NAMES = {
    'Revolute 16': ('arm_yaw', 'arm_2_1'),        # arm base, turns about z
    'Revolute 17': ('arm_shoulder', 'arm_3_1'),
    'Revolute 18': ('arm_elbow', 'arm_4_1'),
    'Revolute 21': ('arm_wrist', 'collector_1'),  # collector / bucket
    'Slider 13': ('gate_slide', 'Gate_1'),
    'Rigid 20': ('arm_mount', 'arm_1_1'),
    # Fusion +x side = right, +y = front
    'Revolute 8': ('wheel_rear_right', 'Wheels__1__1'),
    'Revolute 9': ('wheel_front_right', 'Wheels_1'),
    'Revolute 10': ('wheel_rear_left', 'Wheels__2__1'),
    'Revolute 11': ('wheel_front_left', 'Wheels__3__1'),
}

# Base origin height above the ground = wheel radius (wheel bottoms are at z -0.15
# in the Fusion base frame).
BASE_HEIGHT = 0.15

# Measured masses in kg (link name -> kg). The CAD masses come from Fusion's
# material densities and add up to ~252 kg (base_link alone 187 kg), against
# the 80 kg rule limit, so they are wrong. Weigh the parts and fill this in;
# links not listed keep the CAD mass. Inertia is scaled by the same factor.
MASS_KG = {
    # 'base_link': 30.0,
    # 'Wheels_1': 1.2, 'Wheels__1__1': 1.2, 'Wheels__2__1': 1.2, 'Wheels__3__1': 1.2,
    # 'arm_2_1': 0.4, 'arm_3_1': 0.5, 'arm_4_1': 0.5, 'collector_1': 0.8,
}
RULE_LIMIT_KG = 80.0


def find_src(arg):
    p = Path(arg).expanduser()
    if p.suffix == '.zip':
        tmp = Path(tempfile.mkdtemp(prefix='fusion_urdf_'))
        with zipfile.ZipFile(p) as z:
            z.extractall(tmp)
        p = tmp
    xs = [x for x in p.rglob('urdf/*.xacro') if x.name != 'materials.xacro']
    if len(xs) != 1:
        sys.exit(f'expected one urdf/<name>.xacro under {p}, found {xs}')
    return xs[0].parent.parent, xs[0]


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    src, xacro = find_src(sys.argv[1])
    root = ET.parse(xacro).getroot()
    out = ET.Element('robot', name='bot')
    mat = ET.SubElement(out, 'material', name='silver')
    ET.SubElement(mat, 'color', rgba='0.7 0.7 0.7 1.0')
    ET.SubElement(out, 'link', name='base_footprint')
    fj = ET.SubElement(out, 'joint', name='base_footprint_joint', type='fixed')
    ET.SubElement(fj, 'origin', xyz=f'0 0 {BASE_HEIGHT}', rpy=f'0 0 {-math.pi / 2:.6f}')
    ET.SubElement(fj, 'parent', link='base_footprint')
    ET.SubElement(fj, 'child', link='base_link')
    unknown = []
    total = 0.0
    for el in root:
        tag = el.tag.split('}')[-1]
        if tag == 'link':
            name = el.get('name')
            m = el.find('inertial/mass')
            if m is not None:
                cad = float(m.get('value'))
                kg = MASS_KG.get(name, cad)
                if name in MASS_KG:
                    f = kg / cad
                    m.set('value', f'{kg:.4f}')
                    it = el.find('inertial/inertia')
                    for k, v in it.attrib.items():
                        it.set(k, f'{float(v) * f:.6g}')
                total += kg
            for m in el.iter('mesh'):
                fn = m.get('filename')
                m.set('filename', 'package://bot_arm/meshes/' + fn.split('/')[-1])
            out.append(el)
        elif tag == 'joint':
            name = el.get('name')
            child = el.find('child').get('link')
            if name not in JOINT_NAMES or JOINT_NAMES[name][1] != child:
                unknown.append(f'{name!r} (child {child})')
                continue
            el.set('name', JOINT_NAMES[name][0])
            out.append(el)
    if unknown:
        sys.exit('joints not in JOINT_NAMES (or child changed): ' + ', '.join(unknown))
    print(f'total mass {total:.1f} kg' + (f'  WARNING: over the {RULE_LIMIT_KG:g} kg rule limit; '
          'CAD masses? fill MASS_KG' if total > RULE_LIMIT_KG else ''))
    ET.indent(out)
    dst = PKG / 'urdf' / 'bot.urdf'
    head = ('<?xml version="1.0"?>\n<!-- GENERATED by tools/import_fusion.py from '
            f'{xacro.name}; edit JOINT_NAMES there, not this file. -->\n')
    dst.write_text(head + ET.tostring(out, encoding='unicode') + '\n')
    (PKG / 'meshes').mkdir(exist_ok=True)
    for stl in (src / 'meshes').glob('*.stl'):
        shutil.copy(stl, PKG / 'meshes' / stl.name)
    print(f'wrote {dst} and {len(list((src / "meshes").glob("*.stl")))} meshes')


if __name__ == '__main__':
    main()
