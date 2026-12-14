"""Synthesises the placeholder engine sound: seamless loops of a flat-six at a few engine speeds.

Each loop is a whole number of engine cycles (two revolutions), so it repeats without a click. The sound is built the
way an exhaust makes it: one pressure pulse per firing, three per revolution for a four-stroke six, each pulse a short
burst of filtered noise on a decaying resonance. A boxer six fires its banks alternately and its two exhausts are not
the same length, so the pulses differ a little cylinder to cylinder: that unevenness is the flat-six's rasp.

Made in the repo, so it carries no third-party licence. Phase 13 replaces it with recorded or granular audio.
Output: 48 kHz mono 16-bit WAVs, Saved/Generated/Audio/engine_<rpm>.wav. The game crossfades and pitch-shifts them
by engine speed (Source/DriveSim/Private/Audio/DSEngineAudio.cpp).
"""
from __future__ import annotations

import array
import math
import pathlib
import random
import wave

RATE = 48000
LOOP_RPM = (1100, 3200, 6200)   # the loops; the game pitches each up and down from here
FIRING_ORDER = (0, 5, 1, 3, 2, 4)  # 1-6-2-4-3-5: banks alternate
SECONDS = 1.5


def loop(rpm: float, seed: int = 7) -> list[float]:
    """One seamless loop, peak 0.8. Plain Python: the editor's Python has no numpy."""
    rng = random.Random(seed)
    cycle = 120.0 / rpm                      # s per engine cycle (two revolutions)
    cycles = max(1, round(SECONDS / cycle))
    n = int(round(cycles * cycle * RATE))    # samples, a whole number of cycles
    out = [0.0] * n
    # Per cylinder: a pulse strength and resonance a little off the others (fixed, so every cycle repeats).
    strength = [1.0 + 0.18 * rng.gauss(0.0, 1.0) for _ in range(6)]
    tone = [1.0 + 0.06 * rng.gauss(0.0, 1.0) for _ in range(6)]
    pulse_len = int(0.012 * RATE)
    base_res = 95.0 + 0.018 * rpm            # Hz: the exhaust's main resonance rises a little with speed
    env = [math.exp(-(i / RATE) / 0.0025) for i in range(pulse_len)]
    decay = [math.exp(-(i / RATE) / 0.006) for i in range(pulse_len)]
    for c in range(cycles):
        for k, cyl in enumerate(FIRING_ORDER):
            start = int(round((c * cycle + k * cycle / 6.0) * RATE))
            w = 2.0 * math.pi * base_res * tone[cyl] / RATE
            for i in range(pulse_len):
                # A short noise burst on the pulse's envelope, plus a thump on the exhaust's resonance.
                body = math.sin(w * i) * decay[i]
                out[(start + i) % n] += strength[cyl] * (0.55 * body + 0.45 * rng.gauss(0.0, 1.0) * env[i])  # wraps: circular
    # Smooth the rasp a little: a one-pole low-pass, run twice round the loop so its start matches its end.
    alpha = math.exp(-2.0 * math.pi * 2500.0 / RATE)
    y = 0.0
    filtered = out
    for _ in range(2):
        filtered = [0.0] * n
        for i in range(n):
            y = (1.0 - alpha) * out[i] + alpha * y
            filtered[i] = y
    mean = sum(filtered) / n
    peak = max(abs(v - mean) for v in filtered) + 1e-9
    return [(v - mean) / peak * 0.8 for v in filtered]


def write_wav(samples: list[float], path) -> None:
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    pcm = array.array("h", (max(-32768, min(32767, int(round(v * 32767.0)))) for v in samples))
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())


def main(out_dir) -> list[pathlib.Path]:
    paths = []
    for rpm in LOOP_RPM:
        p = pathlib.Path(out_dir) / f"engine_{rpm}.wav"
        write_wav(loop(rpm), p)
        paths.append(p)
        print(f"{p}: {rpm} rpm")
    return paths


if __name__ == "__main__":
    main(pathlib.Path(__file__).resolve().parents[2] / "Saved" / "Generated" / "Audio")
