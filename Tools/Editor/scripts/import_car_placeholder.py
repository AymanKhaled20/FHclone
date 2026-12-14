"""Builds the hero car's placeholder body (Tools/World/car_placeholder.py) and its materials.

/Game/DriveSim/Vehicles/Meshes/SM_911_Placeholder, with MI_Car_Paint, MI_Car_Glass and MI_Car_Tyre on the proving
ground's placeholder master material. Idempotent. Phase 11 replaces all of it with the real car.
"""
import pathlib
import sys

TOOLS = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS / "Editor"))
sys.path.insert(0, str(TOOLS / "World"))
import ds_editor as ds  # noqa: E402
import car_placeholder as cp  # noqa: E402

import unreal  # noqa: E402

ROOT = TOOLS.parent
MASTER = "/Game/DriveSim/ProvingGround/Materials/M_DS_Placeholder"
FOLDER = "/Game/DriveSim/Vehicles/Meshes"
MATERIALS = "/Game/DriveSim/Vehicles/Materials"
OBJ = ROOT / "Saved" / "Generated" / "Car" / "SM_911_Placeholder.obj"

# Slot -> (material, colour, roughness). TileSize 1000 m keeps the master's 1 m grid off the car.
LOOK = {
    "Paint": ("MI_Car_Paint", (0.55, 0.012, 0.010), 0.30),  # a red near Porsche's Guards Red
    "Glass": ("MI_Car_Glass", (0.010, 0.013, 0.016), 0.06),
    "Tyre": ("MI_Car_Tyre", (0.025, 0.025, 0.027), 0.90),
}

for slot, (name, colour, roughness) in LOOK.items():
    ds.create_material_instance(MASTER, f"{MATERIALS}/{name}", {"Color": colour, "Roughness": roughness, "TileSize": 1000.0})

cp.main(ROOT / "Data/Vehicles/porsche_911_carrera_992_2.json", OBJ)
imported = ds.import_asset(str(OBJ), FOLDER, name="SM_911_Placeholder")
sm = next(unreal.load_asset(p) for p in imported if isinstance(unreal.load_asset(p), unreal.StaticMesh))
nanite = sm.get_editor_property("nanite_settings")
if nanite.enabled:
    nanite.enabled = False
    sm.set_editor_property("nanite_settings", nanite)
# The OBJ's groups become slots; match them by name, else by order (Paint, then Glass).
slots = [str(m.get_editor_property("material_slot_name")) for m in sm.get_editor_property("static_materials")]
for i, slot in enumerate(slots):
    key = next((k for k in ("Paint", "Glass") if k.lower() in slot.lower()), ("Paint", "Glass")[min(i, 1)])
    sm.set_material(i, unreal.load_asset(f"{MATERIALS}/{LOOK[key][0]}"))
unreal.EditorAssetLibrary.save_loaded_asset(sm)
ds.log(f"import_car_placeholder: {sm.get_path_name()} slots {slots}")
