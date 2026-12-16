"""DriveSim editor helper library.

Every editor change in this project is a script built on these helpers and run
headless through Tools/Editor/run_editor_script.ps1.

Conventions:
- Positions are metres, rotations are degrees as (pitch, yaw, roll). Conversion
  to Unreal centimetres happens only here.
- Scripts are idempotent: each script owns an outliner folder, clears it with
  delete_by_folder() and rebuilds it, so running a script twice gives the same level.
"""
import json
import os

import unreal

M_TO_CM = 100.0


def log(msg):
    unreal.log(f"[ds] {msg}")


def quit_full_editor():
    """Closes the editor at the end of a script run with run_editor_script.ps1 -FullEditor (a no-op headless)."""
    if os.environ.get("DS_FULL_EDITOR") == "1":
        unreal.SystemLibrary.quit_editor()


def _actors():
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


def _levels():
    return unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)


def _assets():
    return unreal.AssetToolsHelpers.get_asset_tools()


def editor_world():
    return unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()


def _vec_m(v):
    return unreal.Vector(v[0] * M_TO_CM, v[1] * M_TO_CM, v[2] * M_TO_CM)


def _rot_deg(r):
    return unreal.Rotator(pitch=r[0], yaw=r[1], roll=r[2])


def _load_class(actor_class):
    if isinstance(actor_class, str):
        cls = unreal.load_class(None, actor_class)
        if cls is None:
            raise ValueError(f"class not found: {actor_class}")
        return cls
    return actor_class


# ---------------------------------------------------------------- levels

def load_or_create_level(path):
    """Opens the level at `path` (e.g. /Game/DriveSim/Maps/Sandbox), creating it if missing."""
    if unreal.EditorAssetLibrary.does_asset_exist(path):
        ok = _levels().load_level(path)
        log(f"loaded level {path}")
    else:
        ok = _levels().new_level(path)
        log(f"created level {path}")
    if not ok:
        raise RuntimeError(f"could not open level {path}")
    return editor_world()


def save_all():
    """Saves the current level and every dirty asset."""
    _levels().save_current_level()
    unreal.EditorLoadingAndSavingUtils.save_dirty_packages(True, True)
    log("saved")


# ---------------------------------------------------------------- actors

def spawn(actor_class, location_m=(0, 0, 0), rotation_deg=(0, 0, 0), label=None, folder=None, scale=None):
    """Spawns an actor. `actor_class` is a class or a path like '/Script/Engine.PlayerStart'."""
    actor = _actors().spawn_actor_from_class(_load_class(actor_class), _vec_m(location_m), _rot_deg(rotation_deg))
    if actor is None:
        raise RuntimeError(f"spawn failed: {actor_class}")
    if label:
        actor.set_actor_label(label)
    if folder:
        actor.set_folder_path(folder)
    if scale is not None:
        actor.set_actor_scale3d(unreal.Vector(*scale))
    return actor


def spawn_mesh(mesh_path, location_m=(0, 0, 0), rotation_deg=(0, 0, 0), scale=(1, 1, 1), label=None, folder=None, material=None):
    """Spawns a StaticMeshActor showing `mesh_path`, optionally overriding its material."""
    actor = spawn(unreal.StaticMeshActor, location_m, rotation_deg, label, folder, scale)
    smc = actor.static_mesh_component
    smc.set_static_mesh(unreal.load_asset(mesh_path))
    if material:
        smc.set_material(0, unreal.load_asset(material))
    return actor


def all_actors():
    return _actors().get_all_level_actors()


def find_actor(label):
    for a in all_actors():
        if a.get_actor_label() == label:
            return a
    return None


def actors_in_folder(folder):
    out = []
    for a in all_actors():
        path = str(a.get_folder_path())
        if path == folder or path.startswith(folder + "/"):
            out.append(a)
    return out


def delete_by_folder(folder):
    """Destroys every actor in `folder` (and its sub-folders). Returns how many were removed."""
    doomed = actors_in_folder(folder)
    for a in doomed:
        _actors().destroy_actor(a)
    if doomed:
        log(f"removed {len(doomed)} actor(s) from '{folder}'")
    return len(doomed)


def set_props(obj, **props):
    for key, value in props.items():
        obj.set_editor_property(key, value)
    return obj


# ---------------------------------------------------------------- assets

def import_asset(src, dest_path, name=None, options=None):
    """Imports a source file (FBX, GLB, WAV, PNG, EXR...) into `dest_path`. Re-imports replace the old asset."""
    task = unreal.AssetImportTask()
    set_props(task, filename=os.path.abspath(src), destination_path=dest_path, automated=True, replace_existing=True, save=True)
    if name:
        task.set_editor_property("destination_name", name)
    if options is not None:
        task.set_editor_property("options", options)
    _assets().import_asset_tasks([task])
    imported = list(task.get_editor_property("imported_object_paths"))
    if not imported:
        raise RuntimeError(f"import failed: {src}")
    log(f"imported {src} -> {imported}")
    return imported


def _split(path):
    return path.rsplit("/", 1)


def create_material_instance(parent_path, path, params=None):
    """Creates (or updates) a material instance at `path`. `params` maps names to float, (r,g,b[,a]) or texture path."""
    mi = unreal.load_asset(path) if unreal.EditorAssetLibrary.does_asset_exist(path) else None
    if mi is None:
        folder, name = _split(path)
        mi = _assets().create_asset(name, folder, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
    mel = unreal.MaterialEditingLibrary
    mel.set_material_instance_parent(mi, unreal.load_asset(parent_path))
    for key, value in (params or {}).items():
        if isinstance(value, (int, float)):
            mel.set_material_instance_scalar_parameter_value(mi, key, float(value))
        elif isinstance(value, str):
            mel.set_material_instance_texture_parameter_value(mi, key, unreal.load_asset(value))
        else:
            c = list(value) + [1.0] * (4 - len(value))
            mel.set_material_instance_vector_parameter_value(mi, key, unreal.LinearColor(*c))
    mel.update_material_instance(mi)
    unreal.EditorAssetLibrary.save_loaded_asset(mi)
    return mi


def create_data_asset(cls, path, data):
    """Creates (or updates) a data asset of class `cls`, filled from a dict or a JSON file path."""
    if isinstance(data, str):
        with open(data, encoding="utf-8") as f:
            data = json.load(f)
    asset = unreal.load_asset(path) if unreal.EditorAssetLibrary.does_asset_exist(path) else None
    if asset is None:
        folder, name = _split(path)
        factory = unreal.DataAssetFactory()
        factory.set_editor_property("data_asset_class", _load_class(cls))
        asset = _assets().create_asset(name, folder, None, factory)
    set_props(asset, **data)
    unreal.EditorAssetLibrary.save_loaded_asset(asset)
    return asset


# ---------------------------------------------------------------- capture

def capture_screenshot(camera_label, out_png, res=(1920, 1080), warmup_frames=32):
    """Renders the view of the camera actor `camera_label` to a PNG. Needs rendering (no -NullRHI).

    Waits for shader compilation and texture streaming first (otherwise meshes are skipped), then
    renders `warmup_frames` captures so auto exposure, Lumen and temporal history settle.
    """
    cam = find_actor(camera_label)
    if cam is None:
        raise ValueError(f"camera not found: {camera_label}")
    world = editor_world()
    rt = unreal.RenderingLibrary.create_render_target2d(world, res[0], res[1], unreal.TextureRenderTargetFormat.RTF_RGBA8)
    cap = _actors().spawn_actor_from_class(unreal.SceneCapture2D, cam.get_actor_location(), cam.get_actor_rotation())
    try:
        comp = cap.capture_component2d
        set_props(comp, texture_target=rt, capture_source=unreal.SceneCaptureSource.SCS_FINAL_COLOR_LDR,
                  capture_every_frame=False, fov_angle=cam.camera_component.field_of_view)
        unreal.AutomationLibrary.finish_loading_before_screenshot()
        for _ in range(warmup_frames):
            comp.capture_scene()
            unreal.RenderingLibrary.read_render_target_pixel(world, rt, 0, 0)  # flush the render thread
        out_png = os.path.abspath(out_png)
        os.makedirs(os.path.dirname(out_png), exist_ok=True)
        unreal.RenderingLibrary.export_render_target(world, rt, os.path.dirname(out_png), os.path.basename(out_png))
    finally:
        _actors().destroy_actor(cap)
    log(f"screenshot -> {out_png}")
    return out_png


# ---------------------------------------------------------------- reporting

def level_manifest():
    """A sorted list of [label, class, folder, location in metres] for every actor; used to compare levels."""
    rows = []
    for a in all_actors():
        loc = a.get_actor_location()
        rows.append([a.get_actor_label(), a.get_class().get_name(), str(a.get_folder_path()),
                     [round(loc.x / M_TO_CM, 3), round(loc.y / M_TO_CM, 3), round(loc.z / M_TO_CM, 3)]])
    return sorted(rows)
