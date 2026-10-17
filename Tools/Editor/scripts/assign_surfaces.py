"""Re-tags the proving-ground physical materials with their road surfaces (Tools/Editor/ds_surfaces.py) without
rebuilding the map. proving_ground.py does the same as part of a full build; run this after changing only the
mapping. A plain PhysicalMaterial left by an older build is replaced, so prefer a full rebuild in that case.
"""
import os
import sys

TOOLS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(TOOLS, "Editor"))
sys.path.insert(0, os.path.join(TOOLS, "Analysis"))
import ds_surfaces  # noqa: E402
import validate_surfaces as vs  # noqa: E402

import unreal  # noqa: E402

FOLDER = "/Game/DriveSim/ProvingGround/PhysMaterials"

known = set(vs.ids(vs.load()))
for key, (surface_id, wetness, depth) in ds_surfaces.PG_SURFACES.items():
    if surface_id not in known:
        raise RuntimeError(f"assign_surfaces: '{key}' maps to unknown surface '{surface_id}'")
    path = f"{FOLDER}/PM_{key}"
    old = unreal.load_asset(path) if unreal.EditorAssetLibrary.does_asset_exist(path) else None
    friction = old.get_editor_property("friction") if old else 0.7
    ds_surfaces.make_physical_material(path, key, friction)
    unreal.log(f"assign_surfaces: {path} -> {surface_id} (wetness {wetness}, water {depth * 1000:.1f} mm)")
