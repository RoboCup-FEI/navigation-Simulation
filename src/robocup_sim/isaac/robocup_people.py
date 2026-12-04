# Chodec v simulacii cez IsaacSim Replicator Agent (IRA): animovana postava z NVIDIA
# assetov (stahuje sa z S3), po case delay prejde raz zadane body (IRA spravanie
# 'patrol') po navmeshi a v poslednom zostane stat. Pouziva len casti IRA (navmesh, CharacterLoader); scenu, fyziku a ROS
# riadi robocup_isaac.py. Postavy pocas behu posuva AgentsManager z
# omni.metropolis.pipeline.
#
# Navmesh sa peci len z meshov (nie z gprimov ako Cube) a volume treba pred pecenim
# zaregistrovat par aktualizaciami. Kolizia postavy z IRA je len trigger: robot cez
# chodca fyzicky prejde, lidar ho vidi.
import omni.kit.app
import omni.kit.commands
import omni.usd
from isaacsim.core.experimental.utils import app as app_utils
from pxr import Gf, Sdf, UsdGeom

EXTENSIONS = ('omni.anim.navigation.core', 'isaacsim.replicator.agent.core')
CHARACTER = 'Isaac/People/Characters/M_Medical_01/M_Medical_01.usd'


def enable_extensions():
    for ext in EXTENSIONS:
        app_utils.enable_extension(ext)


def bake_navmesh(stage, half_size, height=3.0):
    """Navmesh nad stvorcom 2*half_size okolo pociatku, podlaha je na z=0."""
    import omni.anim.navigation.core as nav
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
    for _ in range(300):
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


async def _load_person(stage, points, speed, delay):
    from isaacsim.replicator.agent.core.configuration.models.character import (CharacterConfig,
                                                                                IRACharacterGroup)
    from isaacsim.replicator.agent.core.configuration.models.defs.behaviors import (
        AnyCharacterBehavior, CharacterPatrolBehavior, CharacterStopBehavior)
    from isaacsim.replicator.agent.core.configuration.models.defs.triggers import (
        AnyCharacterTrigger, CharacterTimeTrigger)
    from isaacsim.replicator.agent.core.randomizer import Randomizer
    from isaacsim.replicator.agent.core.scene_assembly.character_loader import CharacterLoader
    from isaacsim.storage.native import get_assets_root_path

    url = f'{get_assets_root_path()}/{CHARACTER}'

    class OneCharacterLoader(CharacterLoader):
        def _read_assets_from_directory(self, directory_url, file_extensions=None):
            return [url]

    path = [[float(x), float(y), 0.0] for x, y in points]
    # IRA vybera rutiny nahodne podla vahy, nie po poradi: jedina rutina je statie,
    # chodzu spusti casovy trigger a po nej postava znova stoji
    walk = CharacterPatrolBehavior(speed_range=[speed, speed], path_points=path[1:])
    group = IRACharacterGroup(
        num=1, asset_path=url.rsplit('/', 2)[0] + '/', spawn_positions=[tuple(path[0])],
        routines=[AnyCharacterBehavior(value=CharacterStopBehavior(time_range=[1e9, 1e9]))],
        triggers=[AnyCharacterTrigger(value=CharacterTimeTrigger(
            time=max(delay, 0.1), behavior=[AnyCharacterBehavior(value=walk)]))])
    config = CharacterConfig(groups={'person': group})
    return await OneCharacterLoader(config, Randomizer(0), stage).load()


def add_person(simulation_app, stage, points, speed, delay=0.0):
    """Chodec v points[0], po delay [s] simulacie prejde raz body [(x, y), ...] rychlostou speed."""
    from omni.kit.async_engine import run_coroutine
    task = run_coroutine(_load_person(stage, points, speed, delay))
    while not task.done():
        simulation_app.update()
    if task.result() != 1:
        raise RuntimeError(f'person loading failed ({task.result()} characters loaded)')
    print(f'[robocup_people] person walks {points} once at {speed} m/s after {delay} s', flush=True)
