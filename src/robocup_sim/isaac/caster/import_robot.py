"""Generate the caster robot USD from the xacro.

Input:  src/caster_description/description/caster.xacro
Output: src/robocup_sim/isaac/caster/generated/caster/caster.usda (+ payloads/)

Run it again after every change to the xacro/URDF. Don't edit the output by hand:
the lidar and Action Graphs live in robot/caster.usda, which references it, so they
stay when the robot is regenerated. Adapted from Filip's caster-develop branch.

Usage (from any folder, no ROS sourced):
    ~/isaacsim/python.sh src/robocup_sim/isaac/caster/import_robot.py [--ros-distro jazzy]

Steps:
    1. xacro -> temporary URDF (without the RViz visuals of the lidar frames)
    2. URDF -> USD with the Isaac Sim URDF importer (mobile base, fixed joints
       kept, velocity-driven wheels)
    3. select the PhysX physics variant and set the wheel motor torque limit
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import traceback

from isaacsim import SimulationApp

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
PKG = os.path.join(WS, 'src', 'caster_description')
XACRO = os.path.join(PKG, 'description', 'caster.xacro')
GEN_DIR = os.path.join(HERE, 'generated')   # whole folder is replaced on every run

# Drive wheel joints, matched by the importer as a regex.
WHEEL_JOINTS = r'^base_link_(left|right)_wheel$'
WHEEL_DAMPING = 100.0     # Nm*s/rad, approximation (velocity drive gain)
WHEEL_MAX_FORCE = 50.0    # Nm, approximation (URDF has no <limit effort>)

parser = argparse.ArgumentParser()
parser.add_argument('--ros-distro', default='jazzy')
args, _ = parser.parse_known_args()

# Isaac Sim must be started before any omni/pxr/isaacsim module is imported.
simulation_app = SimulationApp({'headless': True})

from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig
from pxr import Usd, UsdPhysics


def run_xacro(urdf_path):
    """Expand caster.xacro into a URDF file at urdf_path."""
    # The xacro uses package://caster_description, which needs the package in the
    # ament index. Make a throwaway index that points caster_description at its
    # source folder, so it works without building the workspace.
    with tempfile.TemporaryDirectory() as prefix:
        index = os.path.join(prefix, 'share', 'ament_index', 'resource_index', 'packages')
        os.makedirs(index)
        open(os.path.join(index, 'caster_description'), 'w').close()
        os.symlink(PKG, os.path.join(prefix, 'share', 'caster_description'))
        # Run xacro in a clean shell with ROS sourced; Isaac's own Python
        # environment must not leak into it.
        subprocess.run(
            ['bash', '-c',
             f'source /opt/ros/{args.ros_distro}/setup.bash'
             f' && export AMENT_PREFIX_PATH="{prefix}:$AMENT_PREFIX_PATH"'
             f' && xacro "{XACRO}" > "{urdf_path}"'],
            env={'HOME': os.path.expanduser('~'), 'PATH': '/usr/bin:/bin'},
            check=True)
    strip_lidar_visuals(urdf_path)


def strip_lidar_visuals(urdf_path):
    """Drop the visuals of the lidar frames (robocup_ws).

    They are only the Fairy housing for RViz. With a visual the importer makes the frame
    a separate massless rigid body on a fixed joint (PhysX then gives it 1 kg); without it
    the frame stays an empty Xform and the housing comes from the Fairy asset."""
    import xml.etree.ElementTree as ET
    tree = ET.parse(urdf_path)
    for link in tree.getroot().findall('link'):
        if link.get('name').startswith('lidar_'):
            for visual in link.findall('visual'):
                link.remove(visual)
    tree.write(urdf_path)


def import_urdf(urdf_path):
    """Import the URDF into GEN_DIR and return the path of the robot USD."""
    shutil.rmtree(GEN_DIR, ignore_errors=True)
    os.makedirs(GEN_DIR)
    cfg = URDFImporterConfig()
    cfg.urdf_path = urdf_path
    cfg.usd_path = GEN_DIR
    cfg.fix_base = False              # mobile robot: not pinned to the world
    cfg.robot_type = 'Wheeled'
    cfg.merge_fixed_joints = False    # keep empty frames like lidar_*_link, imu_link, gps
    # Resolves package://caster_description/... mesh paths.
    cfg.ros_package_paths = [{'name': 'caster_description', 'path': PKG}]
    # Wheels are driven by velocity: stiffness 0, damping = velocity gain.
    cfg.joint_target_type = {WHEEL_JOINTS: 'velocity'}
    cfg.override_joint_stiffness = {WHEEL_JOINTS: 0.0}
    cfg.override_joint_damping = {WHEEL_JOINTS: WHEEL_DAMPING}
    usd_file = URDFImporter(cfg).import_urdf()
    if not usd_file:
        raise RuntimeError(f'URDF import failed for {urdf_path}')
    return usd_file


def finish_asset(usd_file):
    """Settings the importer doesn't make, written into the robot's entry file."""
    stage = Usd.Stage.Open(usd_file)
    stage.SetEditTarget(stage.GetRootLayer())
    # The importer writes physics for several engines as a variant; use PhysX.
    stage.GetDefaultPrim().GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
    # Torque limit of the wheel motors.
    found = []
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName() in (
                'base_link_left_wheel', 'base_link_right_wheel'):
            UsdPhysics.DriveAPI.Apply(prim, 'angular').CreateMaxForceAttr().Set(WHEEL_MAX_FORCE)
            found.append(prim.GetPath())
    # Fails loudly if the wheel joints were renamed in the xacro.
    if len(found) != 2:
        raise RuntimeError(f'expected 2 wheel joints, found {found}')
    stage.GetRootLayer().Save()


def main():
    with tempfile.TemporaryDirectory() as tmp:
        urdf_path = os.path.join(tmp, 'caster.urdf')
        run_xacro(urdf_path)
        usd_file = import_urdf(urdf_path)
    finish_asset(usd_file)
    print(f'[import_robot] {usd_file}', flush=True)


# simulation_app.close() ends the process, so print the error and set the
# exit code before closing.
exit_code = 0
try:
    main()
except Exception:
    traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    exit_code = 1
finally:
    simulation_app.close()
sys.exit(exit_code)
