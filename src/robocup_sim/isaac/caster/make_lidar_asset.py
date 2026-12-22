"""Generate the RoboSense Fairy lidar USD from its YAML config.

Input:  config/robosense_fairy.yaml (next to this script)
Output: assets/sensors/robosense_fairy.usda

Run it once, and again after every change to the YAML. The asset holds only the
sensor: a housing model, the RTX lidar (OmniLidar) and an IMU. The Action Graphs
that publish its data to ROS 2 live in isaac/robot/caster.usda and are edited in
the GUI, not here.

Usage (from any folder, no ROS sourced):
    ~/isaacsim/python.sh src/robocup_sim/isaac/caster/make_lidar_asset.py [--config other.yaml]

Hierarchy (origin of /robosense_fairy = lidar measurement centre = lidar_link):
    /robosense_fairy     Xform, default prim
      housing/           visual model (cylinder 75 x 70 mm), no colliders
      lidar              OmniLidar, X forward, Z up
      imu                IsaacImuSensor
"""
import argparse
import os
import sys
import traceback

import yaml
from isaacsim import SimulationApp

ISAAC = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.join(ISAAC, 'config', 'robosense_fairy.yaml')
OUT_DIR = os.path.join(ISAAC, 'assets', 'sensors')

parser = argparse.ArgumentParser()
parser.add_argument('--config', default=DEFAULT_CONFIG)
args, _ = parser.parse_known_args()

# Isaac Sim must be started before any omni/pxr/isaacsim module is imported.
simulation_app = SimulationApp({'headless': True})

import omni.usd
from isaacsim.sensors.experimental.physics import IMU
from isaacsim.sensors.experimental.rtx import Lidar
from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

# Attribute name prefixes of the RTX lidar model.
CORE = 'omni:sensor:Core:'
EMITTER = CORE + 'emitterState:s001:'
EMITTER_STATE = 'OmniSensorGenericLidarCoreEmitterStateAPI:s001'


def rotary_lidar_attributes(p):
    """Translate the YAML lidar section into RTX lidar attributes."""
    ch = p['channels']
    n = ch['count']
    hz = p['scan_rate_hz']
    # Firings per second: one firing per horizontal step, scan_rate times per second.
    firing_hz = int(round(hz * 360.0 / p['horizontal_resolution_deg']))
    # The n channels of one firing are fired one after another within that time.
    step_ns = int(1e9 / firing_hz / n)
    # Channels spread evenly across the vertical field of view.
    lo, hi = ch['elevation_min_deg'], ch['elevation_max_deg']
    elevations = [lo + (hi - lo) * i / (n - 1) for i in range(n)]
    return {
        CORE + 'scanType': p['scan_type'],
        CORE + 'rotationDirection': p['rotation_direction'],
        CORE + 'scanRateBaseHz': hz,
        CORE + 'patternFiringRateHz': firing_hz,
        CORE + 'reportRateBaseHz': firing_hz,
        CORE + 'numberOfEmitters': n,
        CORE + 'numberOfChannels': n,
        CORE + 'nearRangeM': p['near_range_m'],
        CORE + 'rangeOffsetM': p['range_offset_m'],
        CORE + 'farRangeM': p['far_range_m'],
        CORE + 'minReflectance': p['min_reflectance'],
        CORE + 'minReflectionRangeM': p['min_reflectance_range_m'],
        CORE + 'rangeAccuracyM': p['range_accuracy_m'],
        CORE + 'rangeResolutionM': p['range_resolution_m'],
        CORE + 'maxReturns': p['max_returns'],
        # Per-channel arrays: all emitters point straight ahead (azimuth 0),
        # the spinning head sweeps them around.
        EMITTER + 'azimuthDeg': Vt.FloatArray([0.0] * n),
        EMITTER + 'elevationDeg': Vt.FloatArray(elevations),
        EMITTER + 'fireTimeNs': Vt.UIntArray([i * step_ns for i in range(n)]),
        EMITTER + 'channelId': Vt.UIntArray(list(range(1, n + 1))),
    }


def create_lidar(stage, path, p):
    """Create the RTX lidar prim and apply the Fairy parameters to it."""
    # accumulate_outputs: publish one full 360 deg scan per message, not partial slices.
    Lidar.create(path=path, tick_rate=float(p['scan_rate_hz']), schemas=[EMITTER_STATE],
                 accumulate_outputs=True)
    prim = stage.GetPrimAtPath(path)
    for name, value in rotary_lidar_attributes(p).items():
        attr = prim.GetAttribute(name)
        # Isaac Sim 6.0+ no longer creates this attribute, so add it.
        if not attr.IsValid() and name == CORE + 'reportRateBaseHz':
            attr = prim.CreateAttribute(name, Sdf.ValueTypeNames.UInt)
        # Any other missing attribute means the lidar schema changed: stop.
        if not attr.IsValid():
            raise RuntimeError(f'{path}: no attribute {name}')
        attr.Set(value)


def material(stage, path, color, roughness, metallic):
    """Simple UsdPreviewSurface material."""
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + '/Shader')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return mat


def cylinder(stage, path, radius, z0, z1, color, mat):
    """Vertical cylinder from height z0 to z1."""
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateAxisAttr(UsdGeom.Tokens.z)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(z1 - z0)
    cyl.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdGeom.XformCommonAPI(cyl).SetTranslate(Gf.Vec3d(0.0, 0.0, (z0 + z1) / 2))
    UsdShade.MaterialBindingAPI.Apply(cyl.GetPrim()).Bind(mat)


def create_housing(stage, root, h):
    """Housing as three stacked cylinders: base, optical window, cap.

    Heights are measured from the measurement centre (the asset origin), so the
    bottom of the housing is at -optical_center_m.
    """
    r = h['diameter_m'] / 2
    off = h['optical_center_m']
    z_bottom, z_top = -off, h['height_m'] - off
    z_win0, z_win1 = h['window_bottom_m'] - off, h['window_top_m'] - off
    UsdGeom.Xform.Define(stage, root + '/housing')
    looks = root + '/housing/Looks'
    body = material(stage, looks + '/body', h['body_color'], 0.4, 0.6)
    window = material(stage, looks + '/window', h['window_color'], 0.1, 0.0)
    cylinder(stage, root + '/housing/base', r, z_bottom, z_win0, h['body_color'], body)
    # Window 1 mm narrower so the edge of the housing is visible.
    cylinder(stage, root + '/housing/window', r - 0.001, z_win0, z_win1, h['window_color'], window)
    cylinder(stage, root + '/housing/cap', r, z_win1, z_top, h['body_color'], body)


def main():
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    # Output file and root prim are named after the config file.
    name = os.path.splitext(os.path.basename(args.config))[0]
    out_file = os.path.join(OUT_DIR, name + '.usda')
    root = '/' + name

    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    # Default prim = what a reference to this file brings in.
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())

    create_housing(stage, root, cfg['housing'])
    create_lidar(stage, root + '/lidar', cfg['lidar'])
    if cfg.get('imu'):
        IMU.create(root + '/imu')

    # Keep only the sensor: Isaac also adds /Render and other viewport prims
    # to every new stage, which must not end up in the asset.
    for prim in stage.GetPseudoRoot().GetChildren():
        if prim.GetPath() != Sdf.Path(root):
            stage.RemovePrim(prim.GetPath())

    layer = stage.GetRootLayer()
    layer.documentation = (f'RoboSense Fairy asset, generated by make_lidar_asset.py from '
                           f'config/{os.path.basename(args.config)}. Do not edit by hand.')
    os.makedirs(OUT_DIR, exist_ok=True)
    if not layer.Export(out_file):
        raise RuntimeError(f'export failed: {out_file}')
    print(f'[make_lidar_asset] {out_file}', flush=True)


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
