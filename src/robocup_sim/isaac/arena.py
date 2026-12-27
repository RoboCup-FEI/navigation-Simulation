# Umiestnenie areny do sceny: mierka na metre, os Z hore, stred v (0, 0), podlaha v z = 0
# a otvorene posuvne dvere. Pouziva ho simulacia (robocup_isaac.py) aj vyroba mapy pre AMCL
# (make_arena_map.py), aby mapa sedela so scenou. Potrebuje len pxr, nie beziaci Isaac.
from pxr import Gf, Usd, UsdGeom

# Posuvne dvere areny su v USD len pootvorene. Pri nacitani sa kridlo posunie po kolajnici
# (svetove suradnice v metroch), subor areny sa nemeni. SlidingDoor_02 (cesta do bodu B):
# priechod 0.81 -> 1.61 m; nad 0.9 m by klucka narazila do zarubne. SlidingDoor_01 (OR):
# 0.60 -> 1.20 m, najviac 0.65 m.
DOOR_SHIFT = {'CT/SlidingDoor_02': (0.0, 0.8, 0.0),
              'OR/SlidingDoor_01': (0.0, -0.6, 0.0)}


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


def place_arena(stage, usd_file):
    """Reference the arena under /World/environment. Returns its Xform and world bounds."""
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
    return env, box
