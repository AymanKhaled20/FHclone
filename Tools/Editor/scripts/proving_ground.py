"""Builds /Game/DriveSim/Maps/ProvingGround from Data/ProvingGround/layout.json.

Idempotent: everything lives in the 'ProvingGround' outliner folder, which is cleared and rebuilt on each run;
materials, physical materials and generated meshes are updated in place. Shaped surfaces come from
Tools/World/pg_geometry.py (OBJ, complex-as-simple collision). Placeholder look until the Phase 14 City Sample
import swaps in real asphalt, markings and barriers.

Ends with a self-check: line traces at known spots must hit the surface at the height the layout specifies.
"""
import math
import os
import pathlib
import sys

TOOLS = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS / "Editor"))
sys.path.insert(0, str(TOOLS / "World"))
import ds_editor as ds  # noqa: E402
import ds_surfaces  # noqa: E402
import pg_geometry as pg  # noqa: E402

import unreal  # noqa: E402

MAP = "/Game/DriveSim/Maps/ProvingGround"
ROOT = "ProvingGround"
PG = "/Game/DriveSim/ProvingGround"
MASTER = f"{PG}/Materials/M_DS_Placeholder"
GEN_DIR = TOOLS.parent / "Saved" / "Generated" / "ProvingGround"
CUBE = "/Engine/BasicShapes/Cube"
CONE = "/Engine/BasicShapes/Cone"
CYLINDER = "/Engine/BasicShapes/Cylinder"

# Surface key -> (colour, roughness, UE friction). The tyres do not use the friction: each key's physical material
# is a UDSPhysicalMaterial naming its road surface (Tools/Editor/ds_surfaces.py, Data/Surfaces/surfaces.json).
SURFACES = {
    "asphalt":     ((0.06, 0.06, 0.065), 0.80, 1.00),
    "asphalt_wet": ((0.025, 0.03, 0.04), 0.15, 0.65),
    "asphalt_flooded": ((0.02, 0.035, 0.06), 0.05, 0.65),
    "concrete":    ((0.35, 0.35, 0.33), 0.85, 0.95),
    "gravel":      ((0.42, 0.36, 0.27), 0.95, 0.60),
    "grass":       ((0.07, 0.13, 0.05), 0.95, 0.40),
    "dirt":        ((0.24, 0.15, 0.08), 0.95, 0.55),
    "kerb":        ((0.60, 0.04, 0.03), 0.70, 0.90),
    "kerb_white":  ((0.80, 0.80, 0.78), 0.70, 0.90),
    "marking":     ((0.85, 0.85, 0.80), 0.60, 0.80),
    "marking_yel": ((0.85, 0.60, 0.05), 0.60, 0.80),
    "cone":        ((0.95, 0.25, 0.02), 0.50, 0.80),
    "rail":        ((0.30, 0.30, 0.32), 0.40, 0.50),
}


def mi(key):
    return f"{PG}/Materials/MI_PG_{key}"


def pm(key):
    return f"{PG}/PhysMaterials/PM_{key}"


# ---------------------------------------------------------------- assets

def build_master_material():
    """Two-sided colour x world-aligned 1 m grid. Parameters: Color, Roughness, TileSize (m)."""
    mel = unreal.MaterialEditingLibrary
    if unreal.EditorAssetLibrary.does_asset_exist(MASTER):
        mat = unreal.load_asset(MASTER)
        mel.delete_all_material_expressions(mat)
    else:
        folder, name = MASTER.rsplit("/", 1)
        mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, folder, unreal.Material, unreal.MaterialFactoryNew())
    mat.set_editor_property("two_sided", True)
    E = lambda cls, x, y: mel.create_material_expression(mat, cls, x, y)  # noqa: E731
    color = E(unreal.MaterialExpressionVectorParameter, -600, -200)
    color.set_editor_property("parameter_name", "Color")
    color.set_editor_property("default_value", unreal.LinearColor(0.5, 0.5, 0.5, 1))
    rough = E(unreal.MaterialExpressionScalarParameter, -600, 200)
    rough.set_editor_property("parameter_name", "Roughness")
    rough.set_editor_property("default_value", 0.8)
    tile = E(unreal.MaterialExpressionScalarParameter, -1200, 100)
    tile.set_editor_property("parameter_name", "TileSize")
    tile.set_editor_property("default_value", 1.0)
    tile_cm = E(unreal.MaterialExpressionMultiply, -1000, 100)
    tile_cm.set_editor_property("const_b", 100.0)
    mel.connect_material_expressions(tile, "", tile_cm, "A")
    wp = E(unreal.MaterialExpressionWorldPosition, -1200, -50)
    mask = E(unreal.MaterialExpressionComponentMask, -1000, -50)
    mask.set_editor_property("r", True)
    mask.set_editor_property("g", True)
    mask.set_editor_property("b", False)
    mask.set_editor_property("a", False)
    mel.connect_material_expressions(wp, "", mask, "")
    div = E(unreal.MaterialExpressionDivide, -800, 0)
    mel.connect_material_expressions(mask, "", div, "A")
    mel.connect_material_expressions(tile_cm, "", div, "B")
    grid_tex = unreal.load_asset("/Engine/EngineMaterials/DefaultWhiteGrid")
    mul = E(unreal.MaterialExpressionMultiply, -300, -150)
    mel.connect_material_expressions(color, "", mul, "A")
    if grid_tex:
        tex = E(unreal.MaterialExpressionTextureSample, -600, 0)
        tex.set_editor_property("texture", grid_tex)
        mel.connect_material_expressions(div, "", tex, "UVs")
        # Soften the grid: lerp(0.75, 1, grid) keeps it readable without overpowering the colour.
        lerp = E(unreal.MaterialExpressionLinearInterpolate, -450, 0)
        lerp.set_editor_property("const_a", 0.75)
        lerp.set_editor_property("const_b", 1.0)
        mel.connect_material_expressions(tex, "R", lerp, "Alpha")
        mel.connect_material_expressions(lerp, "", mul, "B")
    else:
        mul.set_editor_property("const_b", 1.0)
    mel.connect_material_property(mul, "", unreal.MaterialProperty.MP_BASE_COLOR)
    mel.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    mel.recompile_material(mat)
    unreal.EditorAssetLibrary.save_loaded_asset(mat)


def build_surface_assets():
    for key, (colour, roughness, friction) in SURFACES.items():
        ds.create_material_instance(MASTER, mi(key), {"Color": colour, "Roughness": roughness, "TileSize": 1.0})
        ds_surfaces.make_physical_material(pm(key), key, friction)


def import_shaped_meshes(layout):
    out = {}
    for name, (mesh, surface, collide) in pg.shaped_meshes(layout).items():
        obj = GEN_DIR / f"SM_PG_{name}.obj"
        pg.write_obj(mesh, obj)
        imported = ds.import_asset(str(obj), f"{PG}/Meshes", name=f"SM_PG_{name}")
        sm = next(unreal.load_asset(p) for p in imported if isinstance(unreal.load_asset(p), unreal.StaticMesh))
        # Nanite would build collision from its simplified fallback mesh, flattening the washboard and potholes.
        nanite = sm.get_editor_property("nanite_settings")
        if nanite.enabled:
            nanite.enabled = False
            sm.set_editor_property("nanite_settings", nanite)
        body = sm.get_editor_property("body_setup")
        body.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
        sm.set_material(0, unreal.load_asset(mi(surface)))
        unreal.EditorAssetLibrary.save_loaded_asset(sm)
        out[name] = (sm.get_path_name(), surface, collide)
    return out


# ---------------------------------------------------------------- placement helpers

def surface_actor(actor, surface, collide=True):
    smc = actor.static_mesh_component
    smc.set_material(0, unreal.load_asset(mi(surface)))
    if collide:
        smc.set_collision_profile_name("BlockAll")
        smc.set_phys_material_override(unreal.load_asset(pm(surface)))
    else:
        smc.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    return actor


def slab(label, folder, x, y, surface, thickness=0.3, top=0.0, collide=True, yaw=0.0):
    """Box from x = (x0, x1), y = (y0, y1) with its top face at `top`."""
    (x0, x1), (y0, y1) = x, y
    a = ds.spawn_mesh(CUBE, ((x0 + x1) / 2, (y0 + y1) / 2, top - thickness / 2), (0, yaw, 0),
                      (abs(x1 - x0), abs(y1 - y0), thickness), label=label, folder=folder)
    return surface_actor(a, surface, collide)


def paint(label, folder, x, y, surface="marking", z=0.003):
    return slab(label, folder, x, y, surface, thickness=0.006, top=z, collide=False)


def cone(label, folder, x, y):
    a = ds.spawn_mesh(CONE, (x, y, 0.25), scale=(0.3, 0.3, 0.5), label=label, folder=folder)
    smc = a.static_mesh_component
    smc.set_material(0, unreal.load_asset(mi("cone")))
    smc.set_mobility(unreal.ComponentMobility.MOVABLE)
    smc.set_collision_profile_name("PhysicsActor")
    # Wheel rays trace the WorldDynamic channel: cones must not read as ground, only the chassis knocks them over.
    smc.set_collision_response_to_channel(unreal.CollisionChannel.ECC_WORLD_DYNAMIC, unreal.CollisionResponseType.ECR_IGNORE)
    smc.set_simulate_physics(True)
    smc.set_mass_override_in_kg("", 1.5, True)
    return a


def text(label, folder, x, y, z, msg, yaw=180.0, size=150.0):
    a = ds.spawn(unreal.TextRenderActor, (x, y, z), (0, yaw, 0), label=label, folder=folder)
    tr = a.text_render
    tr.set_text(msg)
    tr.set_editor_property("world_size", size)
    tr.set_editor_property("horizontal_alignment", unreal.HorizTextAligment.EHTA_CENTER)
    tr.set_editor_property("text_render_color", unreal.Color(255, 255, 255, 255))
    return a


# ---------------------------------------------------------------- areas

def build_ground(L):
    g = L["ground"]
    slab("Ground", f"{ROOT}/Ground", g["x"], g["y"], "grass", thickness=1.0, top=g["z"])


def build_straight(L):
    s = L["straight"]
    f = f"{ROOT}/Straight"
    (x0, x1), w = s["x"], s["width"]
    bz0, bz1 = s["braking_zone"]
    slab("Straight", f, (x0 - 30, bz0), (-w / 2, w / 2), "asphalt")
    slab("BrakingZone", f, (bz0, x1), (-w / 2, w / 2), "asphalt")
    ro = s["runoff"]
    slab("Runoff", f, ro["x"], (-ro["width"] / 2, ro["width"] / 2), ro["surface"])
    for side in (-1, 1):
        paint(f"EdgeLine_{'L' if side < 0 else 'R'}", f, (x0, x1), (side * (w / 2 - 0.5) - 0.075, side * (w / 2 - 0.5) + 0.075))
    for k in range(int((bz1 - bz0) / 10) + 1):  # transverse lines every 10 m through the braking zone
        bx = bz0 + 10 * k
        paint(f"BrakeLine_{k:02d}", f, (bx - 0.15, bx + 0.15), (-w / 2 + 1, w / 2 - 1), "marking_yel")
    for k in range(int((x1 - x0) / s["marker_every"]) + 1):
        mx = x0 + s["marker_every"] * k
        board = ds.spawn_mesh(CUBE, (mx, -w / 2 - 3, 1.0), scale=(0.1, 1.6, 2.0), label=f"Marker_{mx:04.0f}", folder=f"{f}/Markers")
        surface_actor(board, "marking")
        text(f"MarkerText_{mx:04.0f}", f"{f}/Markers", mx - 0.06, -w / 2 - 3, 1.2, f"{mx:.0f}", yaw=180.0, size=80.0)
    for gx in s["gates"]:
        tag = f"{gx:07.2f}".replace(".", "_")
        paint(f"GateLine_{tag}", f"{f}/Gates", (gx - 0.1, gx + 0.1), (-w / 2, w / 2))
        for side in (-1, 1):
            post = ds.spawn_mesh(CYLINDER, (gx, side * (w / 2 + 1.5), 1.25), scale=(0.2, 0.2, 2.5),
                                 label=f"GatePost_{tag}_{'L' if side < 0 else 'R'}", folder=f"{f}/Gates")
            surface_actor(post, "marking_yel")


def build_skidpad(L, meshes):
    f = f"{ROOT}/Skidpad"
    for name in ("SkidpadDry", "SkidpadWet", "SkidpadLine"):
        path, surface, collide = meshes[name]
        surface_actor(ds.spawn_mesh(path, label=name, folder=f), surface, collide)


def build_slalom(L):
    s = L["slalom"]
    f = f"{ROOT}/Slalom"
    slab("SlalomPad", f, s["pad"]["x"], s["pad"]["y"], "asphalt")
    for k, (x, y) in enumerate(pg.slalom_cones(L)):
        cone(f"SlalomCone_{k}", f"{f}/Cones", x, y)


def build_lane_change(L):
    lc = L["lane_change"]
    f = f"{ROOT}/LaneChange"
    slab("LaneChangePad", f, lc["pad"]["x"], lc["pad"]["y"], "asphalt")
    for k, (x, y) in enumerate(pg.lane_change_cones(L)):
        cone(f"LaneCone_{k:02d}", f"{f}/Cones", x, y)


def build_kerbs(L, meshes):
    k = L["kerbs"]
    f = f"{ROOT}/Kerbs"
    slab("KerbPad", f, k["pad"]["x"], k["pad"]["y"], "asphalt")
    for name in ("Kerbs", "RumbleStrip"):
        path, surface, collide = meshes[name]
        surface_actor(ds.spawn_mesh(path, label=name, folder=f), surface, collide)


def build_bump_track(L, meshes):
    f = f"{ROOT}/BumpTrack"
    path, surface, collide = meshes["BumpLane"]
    surface_actor(ds.spawn_mesh(path, label="BumpLane", folder=f), surface, collide)


def build_surfaces(L):
    s = L["surfaces"]
    for p in s["pads"]:
        slab(f"Surface_{p['surface']}", f"{ROOT}/Surfaces", p["x"], s["y"], p["surface"], top=0.0)


def build_aquaplane(L):
    a = L["aquaplane"]
    f = f"{ROOT}/Aquaplane"
    (x0, x1), y, w = a["x"], a["y"], a["width"]
    fx0, fx1 = a["flooded_x"]
    slab("AquaplaneRunup", f, (x0, fx0), (y - w / 2, y + w / 2), "asphalt")
    slab("AquaplaneFlooded", f, (fx0, fx1), (y - w / 2, y + w / 2), "asphalt_flooded")
    slab("AquaplaneRunout", f, (fx1, x1), (y - w / 2, y + w / 2), "asphalt")


def build_ramp_and_hill(L, meshes):
    r, h = L["ramp"], L["hill"]
    f = f"{ROOT}/RampHill"
    slab("RampPad", f, (r["x"] - 60, r["landing"][1]), (r["y"] - 10, r["y"] + 10), "asphalt")
    path, surface, collide = meshes["JumpRamp"]
    surface_actor(ds.spawn_mesh(path, label="JumpRamp", folder=f), surface, collide)
    total = 2 * h["length"] + h["plateau"]
    slab("HillPad", f, (h["x"] - 60, h["x"] + total + 60), (h["y"] - h["width"] / 2 - 3, h["y"] + h["width"] / 2 + 3), "asphalt")
    path, surface, collide = meshes["Hill"]
    surface_actor(ds.spawn_mesh(path, label="Hill", folder=f), surface, collide)


def build_oval(L, meshes):
    path, surface, collide = meshes["Oval"]
    surface_actor(ds.spawn_mesh(path, label="Oval", folder=f"{ROOT}/Oval"), surface, collide)


def build_crash(L):
    c = L["crash"]
    f = f"{ROOT}/Crash"
    slab("CrashPad", f, c["pad"]["x"], c["pad"]["y"], "concrete")
    w = c["wall"]
    wall = ds.spawn_mesh(CUBE, (w["x"], w["y"], w["height"] / 2), scale=(w["thickness"], w["length"], w["height"]), label="CrashWall", folder=f)
    surface_actor(wall, "concrete")
    sx0, sx1 = c["sled_rail"]["x"]
    paint("SledRail", f, (sx0, sx1), (c["sled_rail"]["y"] - 0.15, c["sled_rail"]["y"] + 0.15), "rail", z=0.02)
    for k, rail in enumerate(c["launch_rails"]):
        (ax, ay), (bx, by) = rail["from"], rail["to"]
        length = math.hypot(bx - ax, by - ay)
        yaw = math.degrees(math.atan2(by - ay, bx - ax))
        a = ds.spawn_mesh(CUBE, ((ax + bx) / 2, (ay + by) / 2, 0.01), (0, yaw, 0), (length, 0.3, 0.02),
                          label=f"LaunchRail_{k}", folder=f)
        surface_actor(a, "rail", collide=False)


def build_environment(L):
    f = f"{ROOT}/Lighting"
    sun = ds.spawn(unreal.DirectionalLight, (0, 0, 10), (-40, 30, 0), label="Sun", folder=f)
    ds.set_props(sun.light_component, atmosphere_sun_light=True, intensity=10.0, mobility=unreal.ComponentMobility.MOVABLE)
    ds.spawn(unreal.SkyAtmosphere, (0, 0, 0), label="SkyAtmosphere", folder=f)
    sky = ds.spawn(unreal.SkyLight, (0, 0, 10), label="SkyLight", folder=f)
    ds.set_props(sky.light_component, real_time_capture=True, mobility=unreal.ComponentMobility.MOVABLE)
    ds.spawn(unreal.ExponentialHeightFog, (0, 0, 0), label="HeightFog", folder=f)
    ds.spawn(unreal.VolumetricCloud, (0, 0, 0), label="Clouds", folder=f)
    ps = L["player_start"]
    ds.spawn(unreal.PlayerStart, (ps["x"], ps["y"], 1.0), (0, ps["yaw_deg"], 0), label="PlayerStart", folder=f"{ROOT}/Gameplay")
    cams = f"{ROOT}/Cameras"
    ds.spawn(unreal.CameraActor, (-150, -900, 350), (-22, 40, 0), label="Cam_Overview", folder=cams)
    cx, cy = L["skidpad"]["centre"]
    ds.spawn(unreal.CameraActor, (cx - 70, cy - 70, 30), (-20, 45, 0), label="Cam_Skidpad", folder=cams)
    ds.spawn(unreal.CameraActor, (300, -60, 12), (-12, -90, 0), label="Cam_Slalom", folder=cams)


# ---------------------------------------------------------------- self-check

def trace_height(world, x, y):
    start = unreal.Vector(x * 100, y * 100, 5000)
    end = unreal.Vector(x * 100, y * 100, -5000)
    hit = unreal.SystemLibrary.line_trace_single(world, start, end, unreal.TraceTypeQuery.TRACE_TYPE_QUERY1, True, [],
                                                 unreal.DrawDebugTrace.NONE, True)
    if isinstance(hit, tuple):
        hit = next((h for h in hit if isinstance(h, unreal.HitResult)), None)
    if hit is None:
        return None
    t = hit.to_tuple()
    # HitResult exposes no properties to Python: pick the physical material and component out of the tuple.
    phys = next((v for v in t if isinstance(v, unreal.PhysicalMaterial)), None)
    comp = next((v for v in t if isinstance(v, unreal.PrimitiveComponent)), None)
    if not isinstance(phys, unreal.DSPhysicalMaterial) and comp is not None:  # the trace may not return it
        phys = comp.get_editor_property("body_instance").get_editor_property("phys_material_override")
    return (t[0], t[5].z / 100.0, str(phys.get_editor_property("surface_id")) if isinstance(phys, unreal.DSPhysicalMaterial) else None)


def self_check(L):
    world = ds.editor_world()
    lane_y = L["bump_track"]["lane"]["y"]
    cx, cy = L["skidpad"]["centre"]
    ov = L["oval"]
    h = L["hill"]
    expected = [
        ("straight", 100.0, 3.0, 0.0),
        ("ground", -300.0, -900.0, L["ground"]["z"]),
        ("washboard crest", 250.5, lane_y + 2.0, pg.LANE_BASE + 0.05),
        ("sine road crest", 590.0, lane_y + 2.0, pg.LANE_BASE + 0.10),
        ("skidpad wet half", cx, cy + 20.0, 0.0),
        ("hill plateau", h["x"] + h["length"] + h["plateau"] / 2, h["y"], h["grade"] * h["length"]),
        ("oval outer edge", ov["centre"][0] + ov["radius"] + ov["width"] / 2 - 0.05, ov["centre"][1],
         (ov["width"] - 0.05) * math.tan(math.radians(ov["bank_deg"]))),
    ]
    failures = []
    for name, x, y, z in expected:
        got = trace_height(world, x, y)
        ok = got is not None and got[0] and abs(got[1] - z) < 0.01
        ds.log(f"check {name}: expected z {z:.3f}, got {got}")
        if not ok:
            failures.append(name)
    # The physical material under each pad names the right road surface.
    a = L["aquaplane"]
    sx = L["surfaces"]
    surfaces = [
        ("straight surface", 100.0, 3.0, "asphalt"),
        ("ground surface", -300.0, -900.0, "grass"),
        ("flooded strip surface", sum(a["flooded_x"]) / 2, a["y"], "asphalt"),
        ("skidpad wet half surface", cx, cy + 20.0, "asphalt"),
    ] + [(f"{p['surface']} pad surface", sum(p["x"]) / 2, sum(sx["y"]) / 2, ds_surfaces.PG_SURFACES[p["surface"]][0])
         for p in sx["pads"]]
    for name, x, y, sid in surfaces:
        got = trace_height(world, x, y)
        ds.log(f"check {name}: expected '{sid}', got {got}")
        if got is None or str(got[2]) != sid:
            failures.append(name)
    if failures:
        raise RuntimeError(f"proving ground self-check failed: {failures}")


# ---------------------------------------------------------------- main

layout = pg.load_layout()
build_master_material()
ds.load_or_create_level(MAP)
ds.delete_by_folder(ROOT)
build_surface_assets()
meshes = import_shaped_meshes(layout)

build_ground(layout)
build_straight(layout)
build_skidpad(layout, meshes)
build_slalom(layout)
build_lane_change(layout)
build_kerbs(layout, meshes)
build_bump_track(layout, meshes)
build_surfaces(layout)
build_aquaplane(layout)
build_ramp_and_hill(layout, meshes)
build_oval(layout, meshes)
build_crash(layout)
build_environment(layout)
ds.save_all()
self_check(layout)
ds.log(f"ProvingGround built: {len(ds.actors_in_folder(ROOT))} actors in '{ROOT}'")
