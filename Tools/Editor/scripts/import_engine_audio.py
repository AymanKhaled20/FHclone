"""Synthesises the placeholder engine loops (Tools/Audio/engine_loops.py) and imports them as looping sounds.

/Game/DriveSim/Audio/engine_<rpm>, played by UDSEngineAudioComponent on the hero car. Idempotent. Phase 13 replaces
them with recorded or granular audio.
"""
import pathlib
import sys

TOOLS = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS / "Editor"))
sys.path.insert(0, str(TOOLS / "Audio"))
import ds_editor as ds  # noqa: E402
import engine_loops as el  # noqa: E402

import unreal  # noqa: E402

FOLDER = "/Game/DriveSim/Audio"

for wav in el.main(TOOLS.parent / "Saved" / "Generated" / "Audio"):
    imported = ds.import_asset(str(wav), FOLDER, name=wav.stem)
    sound = next(unreal.load_asset(p) for p in imported if isinstance(unreal.load_asset(p), unreal.SoundWave))
    sound.set_editor_property("looping", True)
    unreal.EditorAssetLibrary.save_loaded_asset(sound)
    ds.log(f"import_engine_audio: {sound.get_path_name()} ({sound.get_editor_property('duration'):.3f} s, looping)")
