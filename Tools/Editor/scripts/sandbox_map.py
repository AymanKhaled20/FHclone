"""Builds /Game/DriveSim/Maps/Sandbox: a 1 km flat test level with sky, sun, a PlayerStart and a cube grid.

Idempotent: everything lives in the 'Sandbox' outliner folder, which is cleared and rebuilt on each run.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ds_editor as ds  # noqa: E402

import unreal  # noqa: E402

MAP = "/Game/DriveSim/Maps/Sandbox"
ROOT = "Sandbox"

ds.load_or_create_level(MAP)
ds.delete_by_folder(ROOT)

# Ground: the engine's 1 m plane scaled to 1 km, with the grid material for scale reference.
ds.spawn_mesh("/Engine/BasicShapes/Plane", (0, 0, 0), scale=(1000, 1000, 1), label="Ground", folder=f"{ROOT}/Ground",
              material="/Engine/EngineMaterials/WorldGridMaterial")

# Sky and lighting (Lumen software GI picks these up).
sun = ds.spawn(unreal.DirectionalLight, (0, 0, 10), (-40, 30, 0), label="Sun", folder=f"{ROOT}/Lighting")
ds.set_props(sun.light_component, atmosphere_sun_light=True, intensity=10.0, mobility=unreal.ComponentMobility.MOVABLE)
ds.spawn(unreal.SkyAtmosphere, (0, 0, 0), label="SkyAtmosphere", folder=f"{ROOT}/Lighting")
sky = ds.spawn(unreal.SkyLight, (0, 0, 10), label="SkyLight", folder=f"{ROOT}/Lighting")
ds.set_props(sky.light_component, real_time_capture=True, mobility=unreal.ComponentMobility.MOVABLE)
ds.spawn(unreal.ExponentialHeightFog, (0, 0, 0), label="HeightFog", folder=f"{ROOT}/Lighting")
ds.spawn(unreal.VolumetricCloud, (0, 0, 0), label="Clouds", folder=f"{ROOT}/Lighting")

ds.spawn(unreal.PlayerStart, (0, 0, 1), label="PlayerStart", folder=f"{ROOT}/Gameplay")

# 5 x 5 grid of 1 m cubes, 10 m apart, ahead of the player start.
for ix in range(5):
    for iy in range(5):
        ds.spawn_mesh("/Engine/BasicShapes/Cube", (20 + ix * 10, -20 + iy * 10, 0.5),
                      label=f"Cube_{ix}_{iy}", folder=f"{ROOT}/CubeGrid")

# Fixed camera for screenshot checks.
ds.spawn(unreal.CameraActor, (-15, -25, 12), (-18, 35, 0), label="Cam_Overview", folder=f"{ROOT}/Cameras")

ds.save_all()
ds.log(f"Sandbox built: {len(ds.actors_in_folder(ROOT))} actors in '{ROOT}'")
