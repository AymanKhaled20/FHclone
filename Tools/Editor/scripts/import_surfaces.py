"""Builds the UDSSurfaceLibrary asset /Game/DriveSim/Surfaces/DA_Surfaces from Data/Surfaces/surfaces.json.

The JSON is validated first (Tools/Analysis/validate_surfaces.py); an invalid file stops the import. The vehicles
load this asset at BeginPlay (UDSSurfaceLibrary::DefaultPath). Idempotent: the asset is updated in place.
"""
import os
import sys

TOOLS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(TOOLS, "Editor"))
sys.path.insert(0, os.path.join(TOOLS, "Analysis"))
import ds_editor as ds  # noqa: E402
import validate_surfaces as vs  # noqa: E402

import unreal  # noqa: E402

ROOT = os.path.dirname(TOOLS)
REL = "Data/Surfaces/surfaces.json"
PATH = "/Game/DriveSim/Surfaces/DA_Surfaces"

data = vs.load(os.path.join(ROOT, REL))
with open(os.path.join(ROOT, REL), encoding="utf-8") as f:
    text = f.read()
ds.create_data_asset("/Script/DriveSimPhysics.DSSurfaceLibrary", PATH, {"source_file": REL, "surfaces_json": text})
unreal.log(f"import_surfaces: {PATH} <- {REL} ({len(vs.ids(data))} surfaces: {', '.join(vs.ids(data))})")
