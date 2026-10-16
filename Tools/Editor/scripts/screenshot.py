"""Renders DS_MAP from each of its Cam_* cameras to Saved/Screenshots/<map>_<camera>.png. Run with -Render."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ds_editor as ds  # noqa: E402

import unreal  # noqa: E402

level = os.environ.get("DS_MAP") or "/Game/DriveSim/Maps/Sandbox"
ds.load_or_create_level(level)

saved = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir())
name = level.rsplit("/", 1)[1]
for cam in sorted(a.get_actor_label() for a in ds.all_actors() if a.get_actor_label().startswith("Cam_")):
    ds.capture_screenshot(cam, os.path.join(saved, "Screenshots", f"{name}_{cam[4:]}.png"))
