"""Imports the hero car's model (SourceArt/Cars/porsche_911_992) as a body, four wheels and four calipers.

Source: "2019 Porsche 911 Carrera 4S (992)" by Ddiaz Design, CC BY-NC-SA 4.0 (Docs/Assets/sources.md).
The FBX is in metres with +Y forward and +X to the left. Every part is turned -90 degrees about Z and scaled by 100
into the body frame the pawn uses (cm, +X forward, +Y right, X = 0 at mid-wheelbase, Z = 0 on the ground), then merged:

  SM_911_Body            everything but the wheels and calipers, pivot at the body-frame origin
  SM_911_Wheel_<corner>  rim and tyre, pivot at the wheel centre (the pawn spins and steers it)
  SM_911_Caliper_<corner> pivot at the wheel centre (the pawn steers it, without spin)

Paint and glass slots get the project's car paint and glass; the rest keep the model's own textured materials.
Idempotent: the parts are reimported and the merged meshes replaced.
"""
import json
import pathlib
import sys

TOOLS = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS / "Editor"))
import ds_editor as ds  # noqa: E402

import unreal  # noqa: E402

ROOT = TOOLS.parent
FBX = ROOT / "SourceArt" / "Cars" / "porsche_911_992" / "FINAL_MODEL.fbx"
PARTS = "/Game/DriveSim/Vehicles/Porsche911/Parts"
OUT = "/Game/DriveSim/Vehicles/Porsche911"
MATERIALS = "/Game/DriveSim/Vehicles/Materials"
WORK_LEVEL = "/Temp/DriveSim/L_Assemble911"  # a scratch level for the merge, never saved
CORNERS = {"FL": (1, 1), "FR": (-1, 1), "RL": (1, -1), "RR": (-1, -1)}  # (sign of source X = left, sign of source Y = front)
REPORT = ROOT / "Saved" / "Generated" / "Car" / "car_911_import.json"


def to_body(p):
    """Source metres (x left, y forward, z up) to body-frame cm (x forward, y right, z up), before the wheelbase shift."""
    return (p[1] * 100.0, -p[0] * 100.0, p[2] * 100.0)


def import_parts():
    opts = unreal.FbxImportUI()
    for k, v in dict(import_mesh=True, import_as_skeletal=False, import_materials=True, import_textures=True,
                     import_animations=False).items():
        opts.set_editor_property(k, v)
    data = opts.get_editor_property("static_mesh_import_data")
    for k, v in dict(combine_meshes=False, auto_generate_collision=False, generate_lightmap_u_vs=False).items():
        data.set_editor_property(k, v)
    paths = ds.import_asset(str(FBX), PARTS, options=opts)
    return [m for m in (unreal.load_asset(p) for p in paths) if isinstance(m, unreal.StaticMesh)]


def corner_of(centre):
    sx = 1 if centre.x > 0 else -1
    sy = 1 if centre.y > 0 else -1
    return next(k for k, v in CORNERS.items() if v == (sx, sy))


def classify(meshes):
    """{'Body': [...], 'Wheel_FL': [...], 'Caliper_FL': [...], ...} and the wheel centres (source metres)."""
    groups = {"Body": []}
    centres = {}
    for m in meshes:
        name = m.get_name()
        c = m.get_bounds().origin
        slots = [str(s.get_editor_property("material_slot_name")) for s in m.get_editor_property("static_materials")]
        if "Rims" in name:
            k = corner_of(c)
            groups.setdefault(f"Wheel_{k}", []).append(m)
            centres[k] = (c.x, c.y, c.z)
        elif "Calipers" in name:
            groups.setdefault(f"Caliper_{corner_of(c)}", []).append(m)
        elif name.startswith("polySurface") or any("Wheel1A" in s or s == "BL_RIM" for s in slots):
            groups.setdefault(f"Wheel_{corner_of(c)}", []).append(m)
        else:
            groups["Body"].append(m)
    if sorted(centres) != sorted(CORNERS):
        raise RuntimeError(f"expected one rim per corner, found {sorted(centres)}")
    return groups, centres


def set_materials(mesh):
    for i, s in enumerate(mesh.get_editor_property("static_materials")):
        slot = str(s.get_editor_property("material_slot_name")).lower()
        if "vpnt" in slot:
            mesh.set_material(i, unreal.load_asset(f"{MATERIALS}/MI_Car_Paint"))
        elif "vgla" in slot:
            mesh.set_material(i, unreal.load_asset(f"{MATERIALS}/MI_Car_Glass"))


def merge(parts, pivot_src, name):
    """Spawns the parts in the body frame relative to `pivot_src` (source metres), merges them, deletes the actors."""
    actors = []
    px, py, pz = to_body(pivot_src)
    for m in parts:
        a = ds.spawn(unreal.StaticMeshActor, (-px / 100.0, -py / 100.0, -pz / 100.0), (0.0, -90.0, 0.0), scale=(100, 100, 100))
        a.static_mesh_component.set_static_mesh(m)
        actors.append(a)
    path = f"{OUT}/SM_911_{name}"
    if unreal.EditorAssetLibrary.does_asset_exist(path):
        unreal.EditorAssetLibrary.delete_asset(path)
    opts = unreal.MergeStaticMeshActorsOptions()
    opts.set_editor_property("destroy_source_actors", True)
    opts.set_editor_property("spawn_merged_actor", False)
    opts.set_editor_property("base_package_name", f"{OUT}/911_{name}")  # the merge prefixes the asset name with SM_
    mesh_opts = opts.get_editor_property("mesh_merging_settings")
    mesh_opts.set_editor_property("pivot_type", unreal.MeshMergePivotType.WORLD_ORIGIN)
    mesh_opts.set_editor_property("merge_materials", False)
    mesh_opts.set_editor_property("generate_light_map_uv", False)
    opts.set_editor_property("mesh_merging_settings", mesh_opts)
    subsystem = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
    if subsystem is None:
        raise RuntimeError("merging needs the full editor: run with Tools/Editor/run_editor_script.ps1 -FullEditor")
    subsystem.merge_static_mesh_actors(actors, opts)
    merged = unreal.load_asset(path)
    if merged is None:
        raise RuntimeError(f"merge failed: {path}")
    nanite = merged.get_editor_property("nanite_settings")
    if nanite.enabled:
        nanite.enabled = False
        merged.set_editor_property("nanite_settings", nanite)
    set_materials(merged)
    unreal.EditorAssetLibrary.save_loaded_asset(merged)
    return merged


def main():
    meshes = import_parts()
    groups, centres = classify(meshes)
    ds.load_or_create_level(WORK_LEVEL)
    # Body frame: X = 0 halfway between the axles (source Y), Z = 0 on the ground the tyres stand on (source z = 0).
    mid_y = 0.5 * (centres["FL"][1] + centres["RL"][1])
    report = {"source": str(FBX.relative_to(ROOT)).replace("\\", "/"), "wheel_centres_cm": {}, "triangles": {}}
    body = merge(groups["Body"], (0.0, mid_y, 0.0), "Body")
    report["triangles"]["Body"] = body.get_num_triangles(0)
    for k, c in centres.items():
        for kind in ("Wheel", "Caliper"):
            m = merge(groups[f"{kind}_{k}"], c, f"{kind}_{k}")
            report["triangles"][f"{kind}_{k}"] = m.get_num_triangles(0)
        x, y, z = to_body((c[0], c[1] - mid_y, c[2]))
        report["wheel_centres_cm"][k] = [round(x, 2), round(y, 2), round(z, 2)]
    lo, hi = body.get_bounds().origin - body.get_bounds().box_extent, body.get_bounds().origin + body.get_bounds().box_extent
    report["body_size_cm"] = [round(hi.x - lo.x, 1), round(hi.y - lo.y, 1), round(hi.z - lo.z, 1)]
    report["wheelbase_cm"] = round(report["wheel_centres_cm"]["FL"][0] - report["wheel_centres_cm"]["RL"][0], 2)
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps(report, indent=1))  # the merged meshes were saved by merge()
    ds.log(f"import_car_911: {json.dumps(report)}")


try:
    main()
except Exception:
    import traceback
    unreal.log_error(traceback.format_exc())  # run_editor_script.ps1 fails the run on any LogPython error
finally:
    ds.quit_full_editor()
