#!/usr/bin/env python3
# Mapa areny pre AMCL (maps/arena.pgm + arena.yaml) priamo z USD, bez jazdy a bez okna Isaacu.
# Obsadene je vsetko, co lidary castera vidia v /scan: povrchy vo vyske 0.05-0.49 m (rovnaky
# rez ako pointcloud_to_laserscan v robocup.launch.py). Suradnice su suradnice areny.
# Volne je to, kam sa da dostat zo startu (cez vchod aj okolie areny), vnutro stien je nezname.
# Bunka 2.5 cm: s 5 cm bola chyba AMCL priemerne 3.7 cm, takto 2 cm.
# Po zmene areny alebo DOOR_SHIFT (arena.py) mapu treba vyrobit znova:
#   ~/isaacsim/python.sh src/robocup_sim/isaac/make_arena_map.py
import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if 'ARENA_MAP_PXR' not in os.environ:
    # pxr je v rozsireni Isaacu; LD_LIBRARY_PATH treba nastavit pred startom Pythonu
    isaac = os.environ.get('ISAACSIM_PATH', os.path.expanduser('~/isaacsim'))
    libs = sorted(glob.glob(os.path.join(isaac, 'extscache', 'omni.usd.libs-*')))
    if not libs:
        sys.exit(f'omni.usd.libs not found in {isaac}/extscache (set ISAACSIM_PATH)')
    env = dict(os.environ, ARENA_MAP_PXR=libs[-1])
    env['PYTHONPATH'] = os.pathsep.join([libs[-1], env.get('PYTHONPATH', '')])
    env['LD_LIBRARY_PATH'] = os.pathsep.join([libs[-1] + '/bin', env.get('LD_LIBRARY_PATH', '')])
    os.execve(sys.executable, [sys.executable, os.path.abspath(__file__), *sys.argv[1:]], env)

import numpy as np
from pxr import Usd, UsdGeom

from arena import place_arena

PKG = os.path.dirname(HERE)
parser = argparse.ArgumentParser()
parser.add_argument('--world', default=os.path.join(
    PKG, 'worlds/robocup_arena/2026_09_01_RoboCup_HCC_Arena_V1.usd'))
parser.add_argument('--out', default=os.path.join(PKG, 'maps', 'arena'))
parser.add_argument('--resolution', type=float, default=0.025)
parser.add_argument('--z', type=float, nargs=2, default=(0.05, 0.49))
parser.add_argument('--start', type=float, nargs=2, default=(8.853, -0.187))
args = parser.parse_args()
RES, MARGIN = args.resolution, 1.0


def triangles(prim, cache):
    mesh = UsdGeom.Mesh(prim)
    points = mesh.GetPointsAttr().Get()
    if not points:
        return np.empty((0, 3, 3))
    world = np.array(cache.GetLocalToWorldTransform(prim))
    pts = np.asarray(points, dtype=np.float64) @ world[:3, :3] + world[3, :3]
    counts = np.array(mesh.GetFaceVertexCountsAttr().Get())
    index = np.array(mesh.GetFaceVertexIndicesAttr().Get())
    first = np.cumsum(counts) - counts
    tris = [np.stack([index[first[counts > k + 2]], index[first[counts > k + 2] + k + 1],
                      index[first[counts > k + 2] + k + 2]], axis=1)
            for k in range(counts.max() - 2)]
    return pts[np.concatenate(tris)]


def slice_points(tris, z):
    """Points every RES/4 along the intersection of the triangles with height z."""
    d = tris[:, :, 2] - z
    hit = (d.min(axis=1) < 0) & (d.max(axis=1) >= 0)
    out = []
    for tri, dist in zip(tris[hit], d[hit]):
        ends = [tri[i, :2] + (tri[j, :2] - tri[i, :2]) * dist[i] / (dist[i] - dist[j])
                for i, j in ((0, 1), (1, 2), (2, 0)) if (dist[i] < 0) != (dist[j] < 0)]
        n = int(np.linalg.norm(ends[1] - ends[0]) / (RES / 4)) + 2
        out.append(ends[0] + np.linspace(0, 1, n)[:, None] * (ends[1] - ends[0]))
    return np.concatenate(out) if out else np.empty((0, 2))


stage = Usd.Stage.CreateInMemory()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
env, _ = place_arena(stage, args.world)
cache = UsdGeom.XformCache()
cloud = []
for prim in Usd.PrimRange(env.GetPrim()):
    if prim.IsA(UsdGeom.Mesh):
        tris = triangles(prim, cache)
        cloud += [slice_points(tris, z) for z in np.arange(args.z[0], args.z[1] + 1e-6, 0.02)]
cloud = np.concatenate(cloud)
origin = np.floor((cloud.min(axis=0) - MARGIN) / RES) * RES
shape = np.ceil((cloud.max(axis=0) + MARGIN - origin) / RES).astype(int)
occupied = np.zeros(shape[::-1], bool)  # [riadok = y, stlpec = x]
cell = np.floor((cloud - origin) / RES).astype(int)
occupied[cell[:, 1], cell[:, 0]] = True

# volne = dosiahnutelne zo startu (4-susedstvo, cez rohy sa neprechadza)
free = np.zeros_like(occupied)
sx, sy = np.floor((np.array(args.start) - origin) / RES).astype(int)
stack = [(sy, sx)]
while stack:
    r, c = stack.pop()
    if 0 <= r < free.shape[0] and 0 <= c < free.shape[1] and not free[r, c] and not occupied[r, c]:
        free[r, c] = True
        stack += [(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)]

image = np.full(occupied.shape, 205, np.uint8)
image[free] = 254
image[occupied] = 0
os.makedirs(os.path.dirname(args.out), exist_ok=True)
with open(args.out + '.pgm', 'wb') as f:
    f.write(b'P5\n%d %d\n255\n' % (shape[0], shape[1]) + image[::-1].tobytes())
with open(args.out + '.yaml', 'w') as f:
    f.write('# vyrobil isaac/make_arena_map.py\n'
            f'image: {os.path.basename(args.out)}.pgm\nmode: trinary\nresolution: {RES}\n'
            f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print(f'{args.out}.pgm: {shape[0]} x {shape[1]} cells, free {free.sum() * RES * RES:.1f} m2')
