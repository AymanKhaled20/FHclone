"""Renders DS_MAP from its Cam_Overview camera to Saved/Screenshots/<map>.png. Run with -Render."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ds_editor as ds  # noqa: E402

import unreal  # noqa: E402

level = os.environ.get("DS_MAP") or "/Game/DriveSim/Maps/Sandbox"
ds.load_or_create_level(level)

saved = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir())
ds.capture_screenshot("Cam_Overview", os.path.join(saved, "Screenshots", level.rsplit("/", 1)[1] + ".png"))
