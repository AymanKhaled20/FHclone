"""Builds the UDSVehicleDefinition data assets from the cited reference data in Data/Vehicles/.

Each JSON is validated against Data/Vehicles/schema.json first (Tools/Analysis/validate_vehicle.py); an invalid
file stops the import. Idempotent: existing assets are updated in place.
"""
import os
import sys

TOOLS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(TOOLS, "Editor"))
sys.path.insert(0, os.path.join(TOOLS, "Analysis"))
import ds_editor as ds  # noqa: E402
import validate_vehicle as vv  # noqa: E402
import derive_tyres as dt  # noqa: E402

import unreal  # noqa: E402

ROOT = os.path.dirname(TOOLS)
FOLDER = "/Game/DriveSim/Vehicles"
CLASS = "/Script/DriveSimPhysics.DSVehicleDefinition"

# JSON file -> asset name.
VEHICLES = {
    "porsche_911_carrera_992_2.json": "DA_Porsche911Carrera992_2",
}

for file_name, asset_name in VEHICLES.items():
    rel = f"Data/Vehicles/{file_name}"
    vehicle = vv.load(os.path.join(ROOT, rel))
    props = vv.sim_params(vehicle)
    props["source_file"] = rel
    # Magic Formula tyres (Tools/Analysis/derive_tyres.py writes them): the text goes into the asset.
    for axle in ("front", "rear"):
        tir = f"Data/Tyres/{dt.file_name(axle, vehicle['tyres'][axle]['size']['text'])}"
        with open(os.path.join(ROOT, tir), encoding="utf-8", errors="replace") as f:
            props[f"tyre_tir_{axle}"] = f.read()  # text mode: newlines already normalised
        props[f"tyre_file_{axle}"] = tir
    path = f"{FOLDER}/{asset_name}"
    ds.create_data_asset(CLASS, path, props)
    unreal.log(f"import_vehicle_json: {path} <- {rel} ({props['display_name']}, {props['mass_kg']:.0f} kg)")
