# Chodec v simulacii cez IsaacSim Replicator Agent (IRA): animovana postava z NVIDIA
# assetov (stahuje sa z S3), po case delay prejde raz zadane body (IRA spravanie
# 'patrol') po navmeshi a v poslednom zostane stat. Pouziva len casti IRA (navmesh, CharacterLoader); scenu, fyziku a ROS
# riadi robocup_isaac.py. Postavy pocas behu posuva AgentsManager z
# omni.metropolis.pipeline.
#
# Navmesh sa peci len z meshov (nie z gprimov ako Cube) a volume treba pred pecenim
# zaregistrovat par aktualizaciami. Kolizia postavy z IRA je len trigger: robot cez
# chodca fyzicky prejde, lidar ho vidi.
#
# Postava sa standardne vyhyba pohyblivym telesam s geometriou, teda aj robotovi:
# ked sa k nej zozadu priblizi na ~1 m, zastavi a caka, kym robot neodide (a robot
# caka na nu). disable_obstacle_avoidance() to po starte simulacie vypne.
#
# add_escort_person(): chodec namiesto trasy ide za primom (escort test, robot vedie
# chodca). Ma vlastny behavior tree (nie IRA rutiny): Wait -> SetSpeed -> MoveTo k bodu
# pri robotovi -> Follow (drzi vzdialenost, cestu priebezne preplanuje po navmeshi).
# K stojacemu primu sa Follow nepriblizi, preto najprv MoveTo. Ulohy zadane priamo
# agentovi (agent.move_to/follow) IRA strom hned prepise na Idle.
# Rychlost chodca pocas Follow sa neda menit (SetSpeed plati len pre dalsie akcie), preto
# EscortLeash: prim, za ktorym chodec ide, nie je priamo robot, ale bod na stope robota,
# ktory sa po nej posuva nahodnym tempom (pace) a robota nepredbehne. Chodec tak
# zaostava, zrychluje aj zastavuje.
#
# Navmesh sa peci s polomerom chodca AGENT_RADIUS: cesta ide aspon tak daleko od
# stien. Predvolenych 0.2 m vedie cestu tesne okolo zarubni a ramena postavy
# (~0.25 m od stredu) prechadzaju stenou; pri 0.35 m sa uz chodec nezmesti do dveri
# v arene. Nastavenie navmeshu je v cm (kit), aj ked je scena v metroch.
import math
import random

import omni.kit.app
import omni.kit.commands
import omni.usd
from isaacsim.core.experimental.utils import app as app_utils
from pxr import Gf, Sdf, UsdGeom

EXTENSIONS = ('omni.anim.navigation.core', 'isaacsim.replicator.agent.core')
CHARACTER = 'Isaac/People/Characters/M_Medical_01/M_Medical_01.usd'
AGENT_RADIUS = 0.30


def enable_extensions():
    for ext in EXTENSIONS:
        app_utils.enable_extension(ext)


def bake_navmesh(stage, half_size, height=3.0):
    """Navmesh nad stvorcom 2*half_size okolo pociatku, podlaha je na z=0."""
    import carb
    import omni.anim.navigation.core as nav
    carb.settings.get_settings().set(
        '/exts/omni.anim.navigation.core/navMesh/config/agentMinRadius', AGENT_RADIUS * 100.0)
    omni.kit.commands.execute('CreateNavMeshVolumeCommand', parent_prim_path=Sdf.Path('/World'),
                              volume_type=nav.NAVMESH_VOLUME_INCLUDE)
    volume = stage.GetPrimAtPath('/World/NavMeshVolume')
    UsdGeom.Xformable(volume).ClearXformOpOrder()
    UsdGeom.Boundable(volume).GetExtentAttr().Set(
        [Gf.Vec3f(-half_size, -half_size, -0.5), Gf.Vec3f(half_size, half_size, height)])
    inav = nav.acquire_interface()
    app = omni.kit.app.get_app()
    for _ in range(5):
        app.update()
    if not inav.start_navmesh_baking():
        raise RuntimeError('navmesh baking did not start (floor must be a mesh, not a gprim)')
    for _ in range(1500):
        app.update()
        if inav.get_navmesh() is not None and not inav.is_navmesh_baking():
            break
    if inav.get_navmesh() is None:
        raise RuntimeError('navmesh baking failed')
    return volume.GetPath()


def walk_direction(points, lookahead=0.5):
    """Jednotkovy smer, ktorym chodec vyrazi z prveho bodu (podla navmesh cesty)."""
    import math

    import carb
    import omni.anim.navigation.core as nav
    (x0, y0), (x1, y1) = points[0], points[1]
    path = nav.acquire_interface().get_navmesh().query_shortest_path(
        start_pos=carb.Float3(x0, y0, 0.0), end_pos=carb.Float3(x1, y1, 0.0))
    target = (x1, y1)
    for q in (path.get_points() if path else []):
        if math.hypot(q.x - x0, q.y - y0) >= lookahead:
            target = (q.x, q.y)
            break
    d = math.hypot(target[0] - x0, target[1] - y0)
    return (target[0] - x0) / d, (target[1] - y0) / d


def _loader(stage, group):
    from isaacsim.replicator.agent.core.configuration.models.character import CharacterConfig
    from isaacsim.replicator.agent.core.randomizer import Randomizer
    from isaacsim.replicator.agent.core.scene_assembly.character_loader import CharacterLoader

    class OneCharacterLoader(CharacterLoader):
        def _read_assets_from_directory(self, directory_url, file_extensions=None):
            return [_character_url()]

    return OneCharacterLoader(CharacterConfig(groups={'person': group}), Randomizer(0), stage)


def _character_url():
    from isaacsim.storage.native import get_assets_root_path
    return f'{get_assets_root_path()}/{CHARACTER}'


def _load(simulation_app, stage, group):
    from omni.kit.async_engine import run_coroutine
    task = run_coroutine(_loader(stage, group).load())
    while not task.done():
        simulation_app.update()
    if task.result() != 1:
        raise RuntimeError(f'person loading failed ({task.result()} characters loaded)')


def _ira_group(points, speed, delay):
    from isaacsim.replicator.agent.core.configuration.models.character import IRACharacterGroup
    from isaacsim.replicator.agent.core.configuration.models.defs.behaviors import (
        AnyCharacterBehavior, CharacterPatrolBehavior, CharacterStopBehavior)
    from isaacsim.replicator.agent.core.configuration.models.defs.triggers import (
        AnyCharacterTrigger, CharacterTimeTrigger)

    path = [[float(x), float(y), 0.0] for x, y in points]
    # IRA vybera rutiny nahodne podla vahy, nie po poradi: jedina rutina je statie,
    # chodzu spusti casovy trigger a po nej postava znova stoji
    walk = CharacterPatrolBehavior(speed_range=[speed, speed], path_points=path[1:])
    return IRACharacterGroup(
        num=1, asset_path=_character_url().rsplit('/', 2)[0] + '/', spawn_positions=[tuple(path[0])],
        routines=[AnyCharacterBehavior(value=CharacterStopBehavior(time_range=[1e9, 1e9]))],
        triggers=[AnyCharacterTrigger(value=CharacterTimeTrigger(
            time=max(delay, 0.1), behavior=[AnyCharacterBehavior(value=walk)]))])


def add_person(simulation_app, stage, points, speed, delay=0.0):
    """Chodec v points[0], po delay [s] simulacie prejde raz body [(x, y), ...] rychlostou speed."""
    _load(simulation_app, stage, _ira_group(points, speed, delay))
    print(f'[robocup_people] person walks {points} once at {speed} m/s after {delay} s', flush=True)


def _node(kind, source, **ports):
    return {'type': kind, 'source': source, 'name': kind, 'portOverrides': ports}


def add_escort_person(simulation_app, stage, start, yaw, approach_prim, target_prim, distance,
                      speed, delay):
    """Chodec v start (x, y) otoceny na yaw [rad]; po delay [s] dojde k primu approach_prim
    a potom ide za primom target_prim vo vzdialenosti distance rychlostou speed."""
    import json
    import math
    import os
    import tempfile

    from isaacsim.replicator.agent.core.configuration.models.character import (
        BehaviorTreeCharacterGroup)
    anim = 'omni.anim.behavior.tree'
    tree = {
        'schemaVersion': '2.0.0',
        'nodeLibraries': [{'name': 'omni.behavior.tree.core', 'version': '1.1'},
                          {'name': anim, 'version': '0.3'}],
        'root': {'type': 'Sequence', 'source': 'omni.behavior.tree.core', 'name': 'Root',
                 'children': [
                     _node('Wait', 'omni.behavior.tree.core', duration=max(delay, 0.1)),
                     _node('SetSpeed', anim, speed=speed),
                     _node('MoveTo', anim, target={'type': 'SdfPath', 'value': approach_prim}),
                     _node('Follow', anim, target={'type': 'SdfPath', 'value': target_prim},
                           distance=distance),
                 ]},
    }
    path = os.path.join(tempfile.gettempdir(), 'robocup_escort_person.json')
    with open(path, 'w') as f:
        json.dump(tree, f, indent=2)
    group = BehaviorTreeCharacterGroup(
        num=1, asset_path=_character_url().rsplit('/', 2)[0] + '/',
        spawn_positions=[(float(start[0]), float(start[1]), 0.0)],
        spawn_orientations=[math.degrees(yaw)], behavior_tree=path)
    _load(simulation_app, stage, group)
    print(f'[robocup_people] person follows {target_prim} at {distance} m, {speed} m/s '
          f'after {delay} s', flush=True)


class EscortLeash:
    """Bod pre Follow chodca. Bez pace je to poloha robota. S pace (min, max) [m/s] ide po
    stope robota rychlostou nahodne z <min, max> vzdy 3-6 s, s pravdepodobnostou stop_prob
    namiesto toho 3-6 s stoji. Tempo sa meni az od prveho pohybu robota."""

    def __init__(self, start, pace=None, stop_prob=0.3, seed=None):
        self.trail = [tuple(start)]
        self.length = [0.0]
        self.s = 0.0
        self.pace = pace
        self.stop_prob = stop_prob
        self.rng = random.Random(seed)
        self.speed = 0.0
        self.until = None

    def update(self, t, dt, robot):
        robot = (float(robot[0]), float(robot[1]))
        step = math.dist(robot, self.trail[-1])
        if step > 0.05:
            self.trail.append(robot)
            self.length.append(self.length[-1] + step)
        if self.pace is None or self.length[-1] == 0.0:
            return robot
        if self.until is None or t >= self.until:
            if self.rng.random() < self.stop_prob:
                self.speed, hold = 0.0, self.rng.uniform(3.0, 6.0)
            else:
                self.speed, hold = self.rng.uniform(*self.pace), self.rng.uniform(3.0, 6.0)
            self.until = t + hold
            print(f'[robocup_people] pace {self.speed:.2f} m/s for {hold:.1f} s', flush=True)
        self.s = min(self.s + self.speed * dt, self.length[-1])
        if self.s >= self.length[-1]:
            return robot
        i = next(i for i in range(len(self.length) - 1, -1, -1) if self.length[i] <= self.s)
        (x0, y0), (x1, y1) = self.trail[i], self.trail[i + 1]
        f = (self.s - self.length[i]) / (self.length[i + 1] - self.length[i])
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0)


_skel_root = None


def _agent():
    """Behavior agent chodca, alebo None (vytvara sa asynchronne az po play)."""
    global _skel_root
    import omni.anim.behavior.core as bh
    from pxr import UsdSkel
    if _skel_root is None:
        stage = omni.usd.get_context().get_stage()
        for prim in stage.Traverse():
            if prim.IsA(UsdSkel.Root):
                _skel_root = str(prim.GetPath())
                break
        if _skel_root is None:
            return None
    return bh.acquire_interface().get_agent(_skel_root)



def disable_obstacle_avoidance():
    """Chodec sa nebude vyhybat robotovi. Volat po play kazdy frame, kym nevrati True
    (agent sa vytvara asynchronne az po spusteni simulacie)."""
    agent = _agent()
    if agent is None:
        return False
    agent.set_obstacle_avoidance_enabled(False)
    print(f'[robocup_people] obstacle avoidance off for {_skel_root}', flush=True)
    return True
