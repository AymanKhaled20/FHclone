# Editor automation

Every editor change (levels, imports, materials, data assets) is a Python script in `Tools/Editor/scripts/`, run headless. Nobody hand-edits levels: the script is the source of truth, and it can be reviewed in a diff and re-run any time.

## Running a script
```powershell
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\sandbox_map.py
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\dump_level.py -Map /Game/DriveSim/Maps/Sandbox
.\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\screenshot.py -Render
```
- The editor runs with `-NullRHI` (no GPU) unless you pass `-Render`, which screenshots need.
- `-Map` reaches the script as the `DS_MAP` environment variable.
- The full editor log goes to `Saved/Logs/EditorScripts/<script>-<time>.log`. Lines logged with `ds.log()` are echoed to the console.
- The runner exits non-zero if the script raises an exception or the editor fails.
- **Close the editor first.** A headless run can't save a map that's open in another editor.

## Writing a script
```python
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ds_editor as ds
import unreal

ds.load_or_create_level("/Game/DriveSim/Maps/MyMap")
ds.delete_by_folder("MyFeature")          # 1. clear what this script owns
ds.spawn(unreal.PointLight, (0, 0, 3), label="Lamp", folder="MyFeature")  # 2. rebuild it
ds.save_all()                             # 3. save
```

## Rules
1. **Idempotent.** A script owns one outliner folder. It clears that folder first, then rebuilds it. Running it twice gives the same level; check with `dump_level.py`, which writes `Saved/LevelManifests/<map>.json`.
2. **Metres and degrees.** `ds_editor` takes positions in metres and rotations as `(pitch, yaw, roll)` in degrees. Only `ds_editor` converts to Unreal centimetres.
3. **Labels are stable IDs.** Give every actor a unique label; other scripts and tests find actors by label.
4. **Assets by path.** Created assets live under `/Game/DriveSim/...`. Creating an asset that already exists updates it in place.
5. **Screenshots** come from the `CameraActor`s placed by the level script. `screenshot.py` captures every camera labelled `Cam_*` to `Saved/Screenshots/<map>_<camera>.png`. `capture_screenshot()` waits for shaders and textures, then renders 32 warm-up frames so exposure and Lumen settle.

## `ds_editor` reference
| Function | Purpose |
|---|---|
| `load_or_create_level(path)` | Open a level, creating it if missing |
| `save_all()` | Save the current level and dirty assets |
| `spawn(cls, location_m, rotation_deg, label, folder, scale)` | Spawn an actor |
| `spawn_mesh(mesh, location_m, rotation_deg, scale, label, folder, material)` | Spawn a static mesh actor |
| `find_actor(label)`, `actors_in_folder(folder)`, `delete_by_folder(folder)` | Find and clear actors |
| `set_props(obj, **props)` | Set editor properties |
| `import_asset(src, dest_path, name, options)` | Import FBX, GLB, WAV, PNG, EXR and similar files |
| `create_material_instance(parent, path, params)` | Create or update a material instance |
| `create_data_asset(cls, path, data)` | Create or update a data asset from a dict or JSON file |
| `capture_screenshot(camera_label, out_png, res)` | Render a camera view to PNG (needs `-Render`) |
| `level_manifest()` | Sorted actor list, used for idempotency checks |

World Partition HLOD building arrives with the World Partition maps in Phase 14.
