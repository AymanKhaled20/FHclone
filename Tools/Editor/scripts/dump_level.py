"""Writes a JSON manifest of every actor in DS_MAP (label, class, folder, location) to Saved/LevelManifests/.

Used to check that build scripts are idempotent: two runs must give identical manifests.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ds_editor as ds  # noqa: E402

import unreal  # noqa: E402

level = os.environ.get("DS_MAP") or "/Game/DriveSim/Maps/Sandbox"
ds.load_or_create_level(level)

out_dir = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir()), "LevelManifests")
os.makedirs(out_dir, exist_ok=True)
out = os.path.join(out_dir, level.rsplit("/", 1)[1] + ".json")
rows = ds.level_manifest()
with open(out, "w", encoding="utf-8") as f:
    json.dump(rows, f, indent=1)
ds.log(f"manifest: {len(rows)} actors -> {out}")
