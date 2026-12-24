# Isaac Sim strana simulacie: nacita arenu z USD, prida robota a napoji ho na ROS 2.
#
# --robot caster (predvolene): robot z caster/robot/caster.usda (prevzaty z Filipovej vetvy
# caster-develop, popis v src/caster_description). Hybe sa fyzikou: /cmd_vel -> diferencialny
# regulator -> rychlost hnacich kolies, castery su volne. Z jeho Action Graphov ostava lidar
# dvoch RoboSense Fairy (/rslidar_points_front a _rear, frame lidar_front_link a lidar_rear_link);
# IMU predneho (/rslidar_imu) sa pocita z pozy robota (PoseImu v robocup_sensors.py),
# klavesnicu, /clock a TF kolies nahradzaju grafy tu (TF kolies robi robot_state_publisher
# z /joint_states). /odom a TF odom -> base_footprint je presna poza z fyziky.
#
# --robot mrvk: robot shoddy z xacro v robocup_description:
#   von: /clock, /odom + TF odom->base_link a senzory podla modelu:
#        v1 (robot.urdf.xacro): 2D lidar Hokuyo -> /scan_raw (frame lidar_frame,
#           robocup.launch.py ho preposiela na /scan)
#        v2 (robot_v2.urdf.xacro): Hesai XT16, Livox Horizon s IMU a kamera
#           Basler, vid robocup_sensors.py
#   dnu: /cmd_vel
#
# Podvozok MRVK je kinematicky: cmd_vel sa nastavi priamo ako rychlost tela a kolesa
# su bez trenia. Fyzikalny 4-kolesovy skid steer v PhysX s tymto URDF
# vibroval, nevedel sa otocit na mieste a prevracal sa.
#
# Spusta ho ../../../run.sh. Rucne cez Python Isaacu zo shellu BEZ
# /opt/ros/<distro> (bridge ma vlastne ROS kniznice pre Python 3.12, distro
# vyberie podla Ubuntu). xacro sa spusta s /opt/ros/$ROBOCUP_ROS_DISTRO (jazzy):
#   env -i HOME=$HOME DISPLAY=$DISPLAY XAUTHORITY=$XAUTHORITY PATH=/usr/bin:/bin \
#     ~/isaacsim/python.sh src/robocup_sim/isaac/robocup_isaac.py
#
# --lio: odometriu pocita Super-LIO na ROS strane (robocup.launch.py lio:=true). Isaac potom
# nepublikuje TF odom -> base_link a presnu pozu dava len na /ground_truth/odom (startova
# poza a porovnanie presnosti).
#
# --person arena: testovacia trasa chodca A -> B v arene cez stredy dveri (PERSON_ROUTES).
# Najkratsia navmesh cesta medzi A a B obchadza zarubne tak tesne, ze ruky postavy
# prechadzaju stenou.
#
# --person-follows-robot D: escort test, robot vedie chodca. Chodec stoji D + 3 m za
# robotom (alebo v --person "x,y"), po --person-delay k nemu dojde na D (predictor publikuje cloveka az po
# pohybe, robot dovtedy caka) a potom ide za nim vo vzdialenosti D od stredu robota
# (robocup_people.add_escort_person). Za robotom ide pomocny prim ESCORT_TARGET (robot
# sa hybe cez PhysX, nie cez USD), bod prichodu je prim ESCORT_APPROACH.
# --person-pace MIN,MAX: chodec pri escorte nejde konstantne, ale nahodnym tempom
# z <MIN, MAX> m/s a obcas na par sekund zastane (robocup_people.EscortLeash).
import argparse
import math
import os
import shutil
import subprocess
import traceback
import xml.etree.ElementTree as ET

import numpy as np

from isaacsim import SimulationApp

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DEFAULT_WORLD = os.path.join(
    WS, 'src/robocup_sim/worlds/robocup_arena/2026_09_01_RoboCup_HCC_Arena_V1.usd')

parser = argparse.ArgumentParser()
parser.add_argument('--world', default=DEFAULT_WORLD,
                    help="USD prostredie, alebo 'empty' (len podlaha 50 x 50 m)")
parser.add_argument('--headless', action='store_true')
# stred chodby: v (0, 0) zadny roh robota v2 zasahuje do ramu dveri a PhysX ho pri
# starte z prekryvu odhodi (posun o centimetre, natocenie o 5-13 deg)
parser.add_argument('--x', type=float, default=1.0)
parser.add_argument('--y', type=float, default=0.0)
parser.add_argument('--yaw', type=float, default=0.0)
parser.add_argument('--robot', choices=['caster', 'mrvk'], default='caster', help='Robot')
parser.add_argument('--model', choices=['v1', 'v2'], default='v2', help='Model robota MRVK')
parser.add_argument('--lio', action='store_true',
                    help='Odometria zo Super-LIO: presna poza len na /ground_truth/odom, bez TF')
parser.add_argument('--person', default='',
                    help='Body chodca "x1,y1 x2,y2 ..." alebo nazov trasy z PERSON_ROUTES (napr. arena)')
parser.add_argument('--person-speed', type=float, default=1.0, help='Rychlost chodca [m/s]')
parser.add_argument('--person-avoids-robot', action='store_true',
                    help='Chodec sa vyhyba robotovi (predvolene nie: inak pri sledovani zastavi)')
parser.add_argument('--person-delay', type=float, default=8.0,
                    help='Kolko sekund simulacie chodec pred startom stoji (kym nabehne ROS)')
parser.add_argument('--spawn-behind', type=float, default=0.0,
                    help='Robot tolko metrov za chodcom, natoceny k nemu (prepise --x --y --yaw)')
parser.add_argument('--person-follows-robot', type=float, default=0.0, metavar='D',
                    help='Chodec ide za robotom vo vzdialenosti D (escort); --person "x,y" = jeho start')
parser.add_argument('--person-pace', default='', metavar='MIN,MAX',
                    help='Pri escorte premenliva rychlost chodca [m/s] so zastaveniami')
parser.add_argument('--frames', type=int, default=0,
                    help='Skonci po tolkych snimkach (0 = bez konca)')
args, _ = parser.parse_known_args()
PERSON_ROUTES = {
    'arena': '8.853,-0.187 7.6,-0.3 5.6,-0.4 4.2,-1.3 3.0,-2.0 1.9,-2.0 0.3,1.87 -0.9,1.87 -1.929,2.481',
}
PERSON = [tuple(float(v) for v in p.split(','))
          for p in PERSON_ROUTES.get(args.person, args.person).split()]
if args.robot == 'caster' and (args.person or args.spawn_behind
                               or args.person_follows_robot):
    parser.error('chodec je zatial len pre --robot mrvk')
if args.lio and args.robot == 'mrvk' and args.model == 'v1':
    parser.error('--lio potrebuje 3D lidar a IMU (--model v2)')
if len(PERSON) == 1 and not args.person_follows_robot:
    parser.error('--person potrebuje aspon dva body')
ESCORT_TARGET = '/World/escort_target'
ESCORT_APPROACH = '/World/escort_approach'
if args.person_follows_robot > 0:
    if len(PERSON) > 1 or args.spawn_behind:
        parser.error('--person-follows-robot berie z --person len start chodca, bez --spawn-behind')
    PERSON = PERSON or [(args.x - (args.person_follows_robot + 3.0) * math.cos(args.yaw),
                         args.y - (args.person_follows_robot + 3.0) * math.sin(args.yaw))]
    APPROACH = (args.x - args.person_follows_robot * math.cos(args.yaw),
                args.y - args.person_follows_robot * math.sin(args.yaw))

simulation_app = SimulationApp({'headless': args.headless})

import isaacsim.core.experimental.utils.app as app_utils

for ext in ('omni.scene.optimizer.core', 'isaacsim.robot.schema', 'isaacsim.ros2.bridge'):
    app_utils.enable_extension(ext)
if PERSON:
    import robocup_people
    robocup_people.enable_extensions()
simulation_app.update()

import omni.graph.core as og
import omni.usd
import usdrt.Sdf
from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from isaacsim.core.rendering_manager import RenderingManager, ViewportManager
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from isaacsim.ros2.nodes import (Ros2ClockGraphConfig, Ros2RtxLidarGraphConfig,
                                 create_ros2_clock_graph, create_ros2_rtx_lidar_graph)
from isaacsim.sensors.experimental.rtx import Lidar
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

# ROS_DISTRO sa Isaacu nedava, bridge by potom hladal systemove ROS kniznice
ROS_DISTRO = os.environ.get('ROBOCUP_ROS_DISTRO', 'jazzy')
# model -> xacro v robocup_description/urdf
MODELS = {'v1': 'robot.urdf.xacro', 'v2': 'robot_v2.urdf.xacro'}
XACRO = MODELS[args.model]
SCAN_FRAME = 'lidar_frame'  # 2D lidar modelu v1
# v2: fyzika 200 Hz, IMU Livoxu publikuje pri kazdom kroku (BMI088 ma 200 Hz; 5 ms deli aj
# 100 ms snimok lidaru), render 50 Hz (4 kroky fyziky na snimok), aby sa kamera a lidary
# nekreslili 200x za sekundu
# caster rovnako: IMU lidaru Fairy
FAST_PHYSICS = args.robot == 'caster' or args.model == 'v2'
PHYSICS_DT = 1.0 / 200.0 if FAST_PHYSICS else 1.0 / 60.0
RENDERING_DT = 1.0 / 50.0 if FAST_PHYSICS else 1.0 / 60.0
MAX_ACCELERATION = 2.0
MAX_ANGULAR_ACCELERATION = 2 * MAX_ACCELERATION / 0.48
CMD_VEL_NODE = '/Graph/ROS_Base/CmdVel'
# kolesa sa vznasaju tesne nad zemou: podvozok je kinematicky a pri kontakte so zemou
# sa kolesa zaborili, fyzika robota odtlacala a trenie brzdilo otacanie
WHEEL_CLEARANCE = 0.005

# Posuvne dvere areny su v USD len pootvorene. Pri nacitani sa kridlo posunie po kolajnici
# (svetove suradnice v metroch), subor areny sa nemeni. SlidingDoor_02 (cesta do bodu B):
# priechod 0.81 -> 1.61 m; nad 0.9 m by klucka narazila do zarubne. SlidingDoor_01 (OR):
# 0.60 -> 1.20 m, najviac 0.65 m.
DOOR_SHIFT = {'CT/SlidingDoor_02': (0.0, 0.8, 0.0),
              'OR/SlidingDoor_01': (0.0, -0.6, 0.0)}

CASTER_USD = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'caster', 'robot', 'caster.usda')
CASTER = '/caster'
CASTER_CHASSIS = CASTER + '/Geometry/base_footprint/base_link'  # koren artikulacie
CASTER_IMU = CASTER_CHASSIS + '/lidar_front_link/robosense_fairy/imu'
# base_link je v caster.xacro 0.1915 m nad base_footprint (polomer kolesa + 0.025)
CASTER_BASE_HEIGHT = 0.1915
# Filipove grafy nahradene tymi tu: klavesnica by bola druhy regulator tych istych kolies,
# IMU z Isaacu pri jazde klame (robocup_sensors.py)
CASTER_OFF_GRAPHS = ('teleop', 'ros_clock', 'ros_tf', 'ros_imu')
# hodnoty z Filipovho teleop grafu; rozchod 0.71, nie 0.56 z caster.xacro: siroke valce
# kolies pri otacani dru oboma okrajmi a robot sa otacal o ~25 % pomalsie (Filip)
CASTER_DRIVE = {'wheelRadius': 0.1665, 'wheelDistance': 0.71, 'maxLinearSpeed': 1.0,
                'maxAngularSpeed': 1.5, 'maxAcceleration': 1.0, 'maxDeceleration': 2.0,
                'maxAngularAcceleration': 3.0}
CASTER_WHEELS = ['base_link_left_wheel', 'base_link_right_wheel']


def build_world(stage, usd_file):
    UsdLux.DomeLight.Define(stage, '/World/DomeLight').CreateIntensityAttr(800.0)
    sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
    sun.CreateIntensityAttr(2000.0)
    UsdGeom.XformCommonAPI(sun).SetRotate((30.0, 20.0, 0.0))

    # mesh, nie Cube: navmesh chodca sa peci len z meshov
    h = 25.0
    floor = UsdGeom.Mesh.Define(stage, '/World/ground')
    floor.CreatePointsAttr([(-h, -h, 0.0), (h, -h, 0.0), (h, h, 0.0), (-h, h, 0.0)])
    floor.CreateFaceVertexCountsAttr([4])
    floor.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    floor.CreateNormalsAttr([(0.0, 0.0, 1.0)] * 4)
    floor.CreateDisplayColorAttr([(0.6, 0.6, 0.6)])
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())

    if usd_file == 'empty':
        ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=[-6.0, -6.0, 6.0],
                                        target=[0.0, 0.0, 0.0])
        return
    load_usd_world(stage, usd_file)


def open_sliding_doors(stage, asset):
    for name, shift in DOOR_SHIFT.items():
        prim = stage.GetPrimAtPath(f'{asset}/{name}')
        if not prim:  # iny svet cez --world
            continue
        parent = UsdGeom.XformCache().GetLocalToWorldTransform(prim.GetParent())
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        op = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, 'open')
        op.Set(parent.GetInverse().TransformDir(Gf.Vec3d(*shift)))
        xf.SetXformOpOrder([op, *ops], xf.GetResetXformStack())


def load_usd_world(stage, usd_file):
    src = Usd.Stage.Open(usd_file)
    scale = UsdGeom.GetStageMetersPerUnit(src)
    y_up = UsdGeom.GetStageUpAxis(src) == UsdGeom.Tokens.y
    env = UsdGeom.Xform.Define(stage, '/World/environment')
    stage.DefinePrim('/World/environment/asset').GetReferences().AddReference(usd_file)
    xf = UsdGeom.XformCommonAPI(env)
    xf.SetScale((scale, scale, scale))
    if y_up:
        xf.SetRotate((90.0, 0.0, 0.0))
    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']) \
        .ComputeWorldBound(env.GetPrim()).ComputeAlignedRange()
    center = (box.GetMin() + box.GetMax()) / 2
    xf.SetTranslate((-center[0], -center[1], -box.GetMin()[2]))
    open_sliding_doors(stage, '/World/environment/asset')
    # Kolizie: siete areny su ulozene v mierke 0.01 (cm) az 0.0001 a PhysX s nimi kolizuje
    # o desiatky cm vedla (robot sa zasekaval pred dverami, Filip, caster-develop "temporary
    # fix for arena"); pri extremne nerovnomernej mierke (posuvne dvere: ~1 km stlacene
    # 2000:1) nepostavi ziadny tvar. Preto samotna arena nekoliduje a kazda jej siet ma
    # neviditelnu kopiu s tymi istymi trojuholnikmi uz vo svetovych suradniciach v metroch.
    # Docasne riesenie: pri presuvani objektov (manipulator) by sa pohol len vizual.
    meshes = 0
    xform_cache = UsdGeom.XformCache()
    # zoznam vopred: kopie pribudaju hned za arenou a PrimRange by presiel aj na ne (nekonecne)
    for prim in [p for p in Usd.PrimRange(env.GetPrim()) if p.IsA(UsdGeom.Mesh)]:
        src = UsdGeom.Mesh(prim)
        points = src.GetPointsAttr().Get()
        if not points:
            continue
        world = np.array(xform_cache.GetLocalToWorldTransform(prim))
        pts = np.asarray(points, dtype=np.float64) @ world[:3, :3] + world[3, :3]
        mesh = UsdGeom.Mesh.Define(stage, f'/World/environment_colliders/m{meshes}_{prim.GetName()}')
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
        mesh.CreateFaceVertexCountsAttr(src.GetFaceVertexCountsAttr().Get())
        mesh.CreateFaceVertexIndicesAttr(src.GetFaceVertexIndicesAttr().Get())
        mesh.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
        meshes += 1
    for prim in Usd.PrimRange(env.GetPrim()):
        if prim.GetName().lower() == 'ceiling':
            UsdGeom.Imageable(prim).MakeInvisible()
    size = box.GetMax() - box.GetMin()
    ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=[0.0, -0.9 * size[1], 0.9 * size[1]],
                                    target=[0.0, 0.0, 0.0])
    print(f'[robocup_isaac] {usd_file}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} m, '
          f'{meshes} mesh colliders in world space (metres)')


def import_robot():
    out_dir = os.path.expanduser('~/.cache/robocup_isaac')
    shutil.rmtree(out_dir, ignore_errors=True)
    os.makedirs(out_dir)
    urdf = os.path.join(out_dir, 'shoddy.urdf')
    xacro_file = os.path.join(WS, 'src/robocup_description/urdf', XACRO)
    subprocess.run(
        ['bash', '-c', f'source /opt/ros/{ROS_DISTRO}/setup.bash && source {WS}/install/setup.bash '
                       f'&& xacro {xacro_file} > {urdf}'],
        env={'HOME': os.path.expanduser('~'), 'PATH': '/usr/bin:/bin'},
        check=True)

    cfg = URDFImporterConfig()
    cfg.urdf_path = urdf
    cfg.usd_path = out_dir
    cfg.fix_base = False
    cfg.merge_fixed_joints = True
    cfg.ros_package_paths = [{'name': 'robocup_description',
                              'path': os.path.join(WS, 'src/robocup_description')}]
    cfg.joint_target_type = 'none'
    usd_file = URDFImporter(cfg).import_urdf()
    if not usd_file:
        raise RuntimeError(f'URDF import failed for {urdf}')
    return usd_file, urdf


def lidar_offset(urdf):
    for joint in ET.parse(urdf).getroot().iter('joint'):
        if joint.find('child').get('link') == SCAN_FRAME:
            assert joint.find('parent').get('link') == 'base_link'
            return [float(v) for v in joint.find('origin').get('xyz').split()]
    raise RuntimeError(f'no joint to {SCAN_FRAME} in {urdf}')


def base_height(urdf):
    """Height of base_link above the floor: lowest wheel point plus WHEEL_CLEARANCE.

    Wheels are the children of continuous joints with a cylinder collision; their
    joint chains to base_link must be pure translations (true for v1 and v2).
    """
    root = ET.parse(urdf).getroot()
    joints = {j.find('child').get('link'): j for j in root.iter('joint')}
    lowest = 0.0
    for joint in root.iter('joint'):
        if joint.get('type') != 'continuous':
            continue
        link = joint.find('child').get('link')
        cylinder = root.find(f"link[@name='{link}']/collision/geometry/cylinder")
        if cylinder is None:
            continue
        z = 0.0
        while link != 'base_link':
            origin = joints[link].find('origin')
            rpy = [float(v) for v in (origin.get('rpy') or '0 0 0').split()]
            assert not any(rpy), f'rotated joint on the way to wheel {link}'
            z += float(origin.get('xyz').split()[2])
            link = joints[link].find('parent').get('link')
        lowest = max(lowest, float(cylinder.get('radius')) - z)
    if not lowest:
        raise RuntimeError(f'no wheels found in {urdf}')
    return lowest + WHEEL_CLEARANCE


def find_prims(root_prim):
    articulation = base_link = None
    for prim in Usd.PrimRange(root_prim):
        if articulation is None and prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            articulation = prim.GetPath().pathString
        if prim.GetName() == 'base_link' and base_link is None:
            base_link = prim.GetPath().pathString
    if not (articulation and base_link):
        raise RuntimeError(f'robot prims not found: articulation={articulation} '
                           f'base_link={base_link}')
    return articulation, base_link


def make_frictionless(stage, robot):
    material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/frictionless')
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr(0.0)
    physics_material.CreateDynamicFrictionAttr(0.0)
    physics_material.CreateRestitutionAttr(0.0)
    # PhysX kombinuje trenie dvoch materialov priemerom: s podlahou bez materialu (0.5)
    # by vyslo 0.25, 'min' dava naozaj 0
    physx_material = PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim())
    physx_material.CreateFrictionCombineModeAttr('min')
    physx_material.CreateRestitutionCombineModeAttr('min')
    UsdShade.MaterialBindingAPI.Apply(robot).Bind(
        material, UsdShade.Tokens.weakerThanDescendants, 'physics')


def create_base_graph(articulation):
    keys = og.Controller.Keys
    target = [usdrt.Sdf.Path(articulation)]
    og.Controller.edit(
        {'graph_path': '/Graph/ROS_Base', 'evaluator_name': 'execution'},
        {
            keys.CREATE_NODES: [
                ('Tick', 'omni.graph.action.OnPlaybackTick'),
                ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
                ('SimTime', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
                ('CmdVel', 'isaacsim.ros2.bridge.ROS2SubscribeTwist'),
                ('Odom', 'isaacsim.core.nodes.IsaacComputeOdometry'),
                ('Pose', 'isaacsim.core.nodes.IsaacReadWorldPose'),
                ('PubOdom', 'isaacsim.ros2.bridge.ROS2PublishOdometry'),
                ('PubTF', 'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'),
                ('Joints', 'isaacsim.sensors.physics.IsaacReadJointState'),
                ('PubJoints', 'isaacsim.ros2.bridge.ROS2PublishJointState'),
            ],
            keys.SET_VALUES: [
                ('SimTime.inputs:resetOnStop', True),
                ('CmdVel.inputs:topicName', '/cmd_vel'),
                ('Odom.inputs:chassisPrim', target),
                ('Pose.inputs:prim', target),
                ('PubOdom.inputs:topicName', '/ground_truth/odom' if args.lio else '/odom'),
                ('PubOdom.inputs:odomFrameId', 'odom'),
                ('PubOdom.inputs:chassisFrameId', 'base_link'),
                ('PubTF.inputs:parentFrameId', 'odom'),
                ('PubTF.inputs:childFrameId', 'base_link'),
                ('Joints.inputs:prim', target),
                ('PubJoints.inputs:topicName', '/joint_states'),
            ],
            keys.CONNECT: [
                ('Tick.outputs:tick', 'CmdVel.inputs:execIn'),
                ('Tick.outputs:tick', 'Odom.inputs:execIn'),
                ('Context.outputs:context', 'CmdVel.inputs:context'),
                ('Odom.outputs:execOut', 'PubOdom.inputs:execIn'),
                *([] if args.lio else [('Odom.outputs:execOut', 'PubTF.inputs:execIn')]),
                # poza zo sveta, nie z IsaacComputeOdometry: ten ju meria od pozy v prvom
                # ticku, a ked robota pri starte nieco posunie (napr. spawn v prekazke),
                # je cely odom pootoceny voci arene. odom = ramec areny
                ('Pose.outputs:translation', 'PubOdom.inputs:position'),
                ('Pose.outputs:orientation', 'PubOdom.inputs:orientation'),
                ('Odom.outputs:linearVelocity', 'PubOdom.inputs:linearVelocity'),
                ('Odom.outputs:angularVelocity', 'PubOdom.inputs:angularVelocity'),
                ('Pose.outputs:translation', 'PubTF.inputs:translation'),
                ('Pose.outputs:orientation', 'PubTF.inputs:rotation'),
                ('Context.outputs:context', 'PubOdom.inputs:context'),
                ('Context.outputs:context', 'PubTF.inputs:context'),
                ('SimTime.outputs:simulationTime', 'PubOdom.inputs:timeStamp'),
                ('SimTime.outputs:simulationTime', 'PubTF.inputs:timeStamp'),
                # joint_states s tou istou peciatkou ako TF odom->base_link, inak RViz
                # kresli kolesa podla starsej pozy tela a pri jazde zaostavaju
                ('Tick.outputs:tick', 'Joints.inputs:execIn'),
                ('Joints.outputs:execOut', 'PubJoints.inputs:execIn'),
                ('Joints.outputs:jointNames', 'PubJoints.inputs:jointNames'),
                ('Joints.outputs:jointPositions', 'PubJoints.inputs:jointPositions'),
                ('Joints.outputs:jointVelocities', 'PubJoints.inputs:jointVelocities'),
                ('Joints.outputs:jointEfforts', 'PubJoints.inputs:jointEfforts'),
                ('Joints.outputs:jointDofTypes', 'PubJoints.inputs:jointDofTypes'),
                ('Joints.outputs:stageMetersPerUnit', 'PubJoints.inputs:stageMetersPerUnit'),
                ('Context.outputs:context', 'PubJoints.inputs:context'),
                ('SimTime.outputs:simulationTime', 'PubJoints.inputs:timeStamp'),
            ],
        },
    )


def add_caster(stage):
    # ako Filipova scena (isaac/scenes/main.usda): prim /caster s referenciou na robota
    prim = stage.DefinePrim(CASTER)
    prim.GetReferences().AddReference(CASTER_USD)
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(args.x, args.y, 0.01))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(
        Gf.Quatf(math.cos(args.yaw / 2), 0.0, 0.0, math.sin(args.yaw / 2)))
    xf.AddScaleOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(1.0, 1.0, 1.0))
    for graph in CASTER_OFF_GRAPHS:
        graph_prim = stage.GetPrimAtPath(f'{CASTER}/Graphs/{graph}')
        if not graph_prim:
            raise RuntimeError(f'caster graph {graph} not found in {CASTER_USD}')
        graph_prim.SetActive(False)
    if not stage.GetPrimAtPath(CASTER_CHASSIS):
        raise RuntimeError(f'{CASTER_CHASSIS} not found in {CASTER_USD}')
    print(f'[robocup_isaac] robot=caster at ({args.x:.2f}, {args.y:.2f}), yaw {args.yaw:.2f}',
          flush=True)


def create_caster_graph():
    keys = og.Controller.Keys
    chassis = [usdrt.Sdf.Path(CASTER_CHASSIS)]
    og.Controller.edit(
        {'graph_path': '/Graph/ROS_Base', 'evaluator_name': 'execution'},
        {
            keys.CREATE_NODES: [
                ('Tick', 'omni.graph.action.OnPlaybackTick'),
                ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
                ('SimTime', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
                ('CmdVel', 'isaacsim.ros2.bridge.ROS2SubscribeTwist'),
                ('Linear', 'omni.graph.nodes.BreakVector3'),
                ('Angular', 'omni.graph.nodes.BreakVector3'),
                ('Drive', 'isaacsim.robot.wheeled_robots.DifferentialController'),
                ('Wheels', 'isaacsim.core.nodes.IsaacArticulationController'),
                ('Odom', 'isaacsim.core.nodes.IsaacComputeOdometry'),
                ('Pose', 'isaacsim.core.nodes.IsaacReadWorldPose'),
                ('BaseHeight', 'omni.graph.nodes.ConstantVector3d'),
                ('Footprint', 'omni.graph.nodes.Subtract'),
                ('PubOdom', 'isaacsim.ros2.bridge.ROS2PublishOdometry'),
                ('PubTF', 'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'),
                ('Joints', 'isaacsim.sensors.physics.IsaacReadJointState'),
                ('PubJoints', 'isaacsim.ros2.bridge.ROS2PublishJointState'),
            ],
            keys.SET_VALUES: [
                ('SimTime.inputs:resetOnStop', True),
                ('CmdVel.inputs:topicName', '/cmd_vel'),
                *[(f'Drive.inputs:{k}', v) for k, v in CASTER_DRIVE.items()],
                ('Wheels.inputs:jointNames', CASTER_WHEELS),
                ('Wheels.inputs:targetPrim', chassis),
                ('Odom.inputs:chassisPrim', chassis),
                ('Pose.inputs:prim', chassis),
                ('BaseHeight.inputs:value', (0.0, 0.0, CASTER_BASE_HEIGHT)),
                ('PubOdom.inputs:topicName', '/ground_truth/odom' if args.lio else '/odom'),
                ('PubOdom.inputs:odomFrameId', 'odom'),
                ('PubOdom.inputs:chassisFrameId', 'base_footprint'),
                ('PubTF.inputs:parentFrameId', 'odom'),
                ('PubTF.inputs:childFrameId', 'base_footprint'),
                ('Joints.inputs:prim', chassis),
                ('PubJoints.inputs:topicName', '/joint_states'),
            ],
            keys.CONNECT: [
                ('Tick.outputs:tick', 'CmdVel.inputs:execIn'),
                ('Context.outputs:context', 'CmdVel.inputs:context'),
                ('CmdVel.outputs:linearVelocity', 'Linear.inputs:tuple'),
                ('CmdVel.outputs:angularVelocity', 'Angular.inputs:tuple'),
                ('Linear.outputs:x', 'Drive.inputs:linearVelocity'),
                ('Angular.outputs:z', 'Drive.inputs:angularVelocity'),
                # regulator kazdy snimok (ako v Filipovom teleop): obmedzenie zrychlenia
                # potrebuje dt aj ked nove cmd_vel nepride
                ('Tick.outputs:tick', 'Drive.inputs:execIn'),
                ('Tick.outputs:deltaSeconds', 'Drive.inputs:dt'),
                ('Tick.outputs:tick', 'Wheels.inputs:execIn'),
                ('Drive.outputs:velocityCommand', 'Wheels.inputs:velocityCommand'),
                ('Tick.outputs:tick', 'Odom.inputs:execIn'),
                ('Odom.outputs:execOut', 'PubOdom.inputs:execIn'),
                # s --lio dava TF odom -> base_footprint lio_odom.py
                *([] if args.lio else [('Odom.outputs:execOut', 'PubTF.inputs:execIn')]),
                # base_footprint: fyzika hybe len base_link, footprint je o CASTER_BASE_HEIGHT nizsie
                ('Pose.outputs:translation', 'Footprint.inputs:a'),
                ('BaseHeight.inputs:value', 'Footprint.inputs:b'),
                ('Footprint.outputs:difference', 'PubOdom.inputs:position'),
                ('Footprint.outputs:difference', 'PubTF.inputs:translation'),
                ('Pose.outputs:orientation', 'PubOdom.inputs:orientation'),
                ('Pose.outputs:orientation', 'PubTF.inputs:rotation'),
                ('Odom.outputs:linearVelocity', 'PubOdom.inputs:linearVelocity'),
                ('Odom.outputs:angularVelocity', 'PubOdom.inputs:angularVelocity'),
                ('Context.outputs:context', 'PubOdom.inputs:context'),
                ('Context.outputs:context', 'PubTF.inputs:context'),
                ('SimTime.outputs:simulationTime', 'PubOdom.inputs:timeStamp'),
                ('SimTime.outputs:simulationTime', 'PubTF.inputs:timeStamp'),
                ('Tick.outputs:tick', 'Joints.inputs:execIn'),
                ('Joints.outputs:execOut', 'PubJoints.inputs:execIn'),
                ('Joints.outputs:jointNames', 'PubJoints.inputs:jointNames'),
                ('Joints.outputs:jointPositions', 'PubJoints.inputs:jointPositions'),
                ('Joints.outputs:jointVelocities', 'PubJoints.inputs:jointVelocities'),
                ('Joints.outputs:jointEfforts', 'PubJoints.inputs:jointEfforts'),
                ('Joints.outputs:jointDofTypes', 'PubJoints.inputs:jointDofTypes'),
                ('Joints.outputs:stageMetersPerUnit', 'PubJoints.inputs:stageMetersPerUnit'),
                ('Context.outputs:context', 'PubJoints.inputs:context'),
                ('SimTime.outputs:simulationTime', 'PubJoints.inputs:timeStamp'),
            ],
        },
    )


class KinematicBase:

    def __init__(self, articulation, height, imu=None):
        # Articulation az v prvom kroku: physics views existuju az po play(), ale
        # podvozok musi drzat robota uz od prveho kroku, inak sa pred nim robot
        # pohne a odometria si zoberie naklonenu pociatocnu pozu
        self.path = articulation
        self.robot = None
        self.height = height
        self.imu = imu
        self.lin = og.Controller.attribute(CMD_VEL_NODE + '.outputs:linearVelocity')
        self.ang = og.Controller.attribute(CMD_VEL_NODE + '.outputs:angularVelocity')
        self.v = self.w = 0.0

    @staticmethod
    def _ramp(current, target, limit):
        step = limit * PHYSICS_DT
        return current + max(-step, min(step, target - current))

    def step(self):
        if self.robot is None:
            self.robot = Articulation(self.path)
        self.v = self._ramp(self.v, float(self.lin.get()[0]), MAX_ACCELERATION)
        self.w = self._ramp(self.w, float(self.ang.get()[2]), MAX_ANGULAR_ACCELERATION)
        positions, orientations = self.robot.get_world_poses()
        x, y, _ = positions.numpy()[0]
        qw, qx, qy, qz = orientations.numpy()[0]
        if self.imu is not None:
            self.imu.step(SimulationManager.get_simulation_time(), positions.numpy()[0],
                          (qw, qx, qy, qz))
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy ** 2 + qz ** 2))
        self.robot.set_world_poses([[x, y, self.height]],
                                   [[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]])
        self.robot.set_velocities([[self.v * math.cos(yaw), self.v * math.sin(yaw), 0.0]],
                                  [[0.0, 0.0, self.w]])


def main():
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())

    build_world(stage, args.world)
    if PERSON:
        robocup_people.bake_navmesh(stage, half_size=12.0)
        if args.person_follows_robot > 0:
            for prim, (x, y) in ((ESCORT_TARGET, (args.x, args.y)), (ESCORT_APPROACH, APPROACH)):
                UsdGeom.XformCommonAPI(UsdGeom.Xform.Define(stage, prim)).SetTranslate((x, y, 0.0))
            robocup_people.add_escort_person(simulation_app, stage, PERSON[0], args.yaw,
                                             ESCORT_APPROACH, ESCORT_TARGET,
                                             args.person_follows_robot, args.person_speed,
                                             args.person_delay)
        else:
            robocup_people.add_person(simulation_app, stage, PERSON, args.person_speed,
                                      args.person_delay)
        if args.spawn_behind > 0:
            dx, dy = robocup_people.walk_direction(PERSON)
            args.x = PERSON[0][0] - args.spawn_behind * dx
            args.y = PERSON[0][1] - args.spawn_behind * dy
            args.yaw = math.atan2(dy, dx)
            print(f'[robocup_isaac] robot spawn behind person: {args.x:.2f} {args.y:.2f} '
                  f'yaw {args.yaw:.2f}', flush=True)

    if args.robot == 'caster':
        run_caster(stage)
        return

    usd_file, urdf = import_robot()
    height = base_height(urdf)
    spawn = UsdGeom.Xform.Define(stage, '/World/shoddy')
    UsdGeom.XformCommonAPI(spawn).SetTranslate((args.x, args.y, height))
    UsdGeom.XformCommonAPI(spawn).SetRotate((0.0, 0.0, math.degrees(args.yaw)))
    robot = stage.DefinePrim('/World/shoddy/robot')
    robot.GetReferences().AddReference(usd_file)
    robot.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
    make_frictionless(stage, robot)
    simulation_app.update()
    articulation, base_link = find_prims(robot)
    print(f'[robocup_isaac] model={args.model} articulation={articulation} base_link={base_link} '
          f'base height {height:.4f} m')

    if args.model == 'v1':
        lidar_path = base_link + '/rtx_lidar'
        Lidar.create(path=lidar_path, config='Example_Rotary_2D', tick_rate=10.0,
                     translations=[lidar_offset(urdf)],
                     attributes={'omni:sensor:Core:nearRangeM': 0.15,
                                 'omni:sensor:Core:farRangeM': 4.0})
    else:
        import robocup_sensors
        sensors = robocup_sensors.create_sensors(stage, base_link, urdf)

    SimulationManager.setup_simulation(dt=PHYSICS_DT, device='cpu')
    RenderingManager.set_dt(RENDERING_DT)
    simulation_app.update()

    create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path='/Graph/ROS_Clock'))
    create_base_graph(articulation)
    if args.model == 'v1':
        create_ros2_rtx_lidar_graph(Ros2RtxLidarGraphConfig(
            graph_path='/Graph/ROS_Lidar', lidar_prim=lidar_path,
            frame_id=SCAN_FRAME, laser_scan_topic='/scan_raw'))
    else:
        robocup_sensors.create_sensor_graphs(sensors)
    simulation_app.update()

    imu = None
    if args.model == 'v2':
        imu = robocup_sensors.PoseImu(robocup_sensors.frame_pose(urdf, 'livox_frame'),
                                      'livox_frame', '/livox/imu', PHYSICS_DT)
    base = KinematicBase(articulation, height, imu)
    SimulationManager.register_callback(lambda dt, context: base.step(),
                                        event=SimulationEvent.PHYSICS_PRE_STEP)
    escort = None
    if args.person_follows_robot > 0:
        escort = UsdGeom.XformCommonAPI(stage.GetPrimAtPath(ESCORT_TARGET))
        pace = tuple(float(v) for v in args.person_pace.split(',')) if args.person_pace else None
        leash = robocup_people.EscortLeash((args.x, args.y), pace)
        sim_time = 0.0
    app_utils.play()
    simulation_app.update()
    print('[robocup_isaac] simulation running', flush=True)
    frame = 0
    avoidance_done = not PERSON or args.person_avoids_robot
    while simulation_app.is_running():
        simulation_app.update()
        frame += 1
        if not avoidance_done:
            avoidance_done = robocup_people.disable_obstacle_avoidance()
        if escort is not None and base.robot is not None:
            t = SimulationManager.get_simulation_time()
            x, y = leash.update(t, t - sim_time, base.robot.get_world_poses()[0].numpy()[0][:2])
            sim_time = t
            escort.SetTranslate((x, y, 0.0))
        if args.frames and frame >= args.frames:
            break
    app_utils.stop()


def start_caster_imu(stage):
    # /rslidar_imu z pozy robota, nie zo senzora IMU v assete (preco, pise robocup_sensors.py)
    import robocup_sensors
    cache = UsdGeom.XformCache()
    mount = cache.ComputeRelativeTransform(stage.GetPrimAtPath(CASTER_IMU),
                                           stage.GetPrimAtPath(CASTER_CHASSIS))[0]
    imu = robocup_sensors.PoseImu(mount.RemoveScaleShear(), 'lidar_front_link', '/rslidar_imu',
                                  PHYSICS_DT)
    # vytvorit pred play(): RigidPrim meni prim a pocas kroku fyziky by rozbil artikulaciu
    body = RigidPrim(CASTER_CHASSIS)

    def step(dt, context):
        if not body.is_physics_tensor_entity_valid():
            return
        positions, orientations = body.get_world_poses()
        imu.step(SimulationManager.get_simulation_time(), positions.numpy()[0],
                 orientations.numpy()[0])

    SimulationManager.register_callback(step, event=SimulationEvent.PHYSICS_PRE_STEP)


def run_caster(stage):
    add_caster(stage)
    SimulationManager.setup_simulation(dt=PHYSICS_DT, device='cpu')
    RenderingManager.set_dt(RENDERING_DT)
    simulation_app.update()
    create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path='/Graph/ROS_Clock'))
    create_caster_graph()
    simulation_app.update()
    start_caster_imu(stage)
    app_utils.play()
    simulation_app.update()
    print('[robocup_isaac] simulation running', flush=True)
    frame = 0
    while simulation_app.is_running():
        simulation_app.update()
        frame += 1
        if args.frames and frame >= args.frames:
            break
    app_utils.stop()


try:
    main()
except BaseException:
    traceback.print_exc()
finally:
    simulation_app.close()
