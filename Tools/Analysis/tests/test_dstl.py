"""Unit tests for the telemetry tools. Run: py -3 -m unittest discover -s Tools/Analysis/tests"""
import pathlib
import sys
import tempfile
import unittest

import numpy as np
import pandas as pd

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import dstl  # noqa: E402
import plot_run  # noqa: E402
import report_card  # noqa: E402

WHEEL_CHANNELS = ["Omega", "SlipRatio", "SlipAngle", "Fz", "Fx", "Fy"]


def synthetic_run(frames=1500, rate=500.0):
    """Accelerate-then-corner run with awkward float values (non-terminating binary fractions)."""
    rng = np.random.default_rng(7)
    t = np.arange(frames) / rate
    cols = {"Time": t, "Step": np.arange(frames, dtype=float), "Speed": 20 * t + 0.1,
            "Ax": 0.3 + 0.01 * rng.standard_normal(frames), "Ay": np.sin(t), "EngineRpm": np.zeros(frames)}
    for name in WHEEL_CHANNELS:
        for w in ("FL", "FR", "RL", "RR"):
            cols[f"{name}_{w}"] = rng.standard_normal(frames) * 1000 / 3
    data = pd.DataFrame(cols).astype(np.float32)
    units = {c: ("km/h" if c == "Speed" else "") for c in data.columns}
    return dstl.Run(data, units, rate, "synthetic tag")


class DstlTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = pathlib.Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_binary_round_trip(self):
        run = synthetic_run()
        dstl.write(run, self.dir / "a.dstl")
        back = dstl.read(self.dir / "a.dstl")
        self.assertEqual(back.tag, run.tag)
        self.assertEqual(back.rate_hz, run.rate_hz)
        self.assertEqual(back.channels, run.channels)
        self.assertEqual(back.units, run.units)
        np.testing.assert_array_equal(back.data.to_numpy(), run.data.to_numpy())
        self.assertAlmostEqual(back.duration, 3.0)

    def test_csv_round_trip_is_bit_exact(self):
        run = synthetic_run()
        dstl.write(run, self.dir / "a.dstl")
        dstl.to_csv(dstl.read(self.dir / "a.dstl"), self.dir / "a.csv")
        back = dstl.from_csv(self.dir / "a.csv")
        self.assertEqual(back.channels, run.channels)
        self.assertEqual(back.units, run.units)
        self.assertEqual(back.rate_hz, run.rate_hz)
        self.assertEqual(back.tag, run.tag)
        np.testing.assert_array_equal(back.data.to_numpy(), run.data.to_numpy())

    def test_truncated_frame_is_ignored(self):
        run = synthetic_run(frames=10)
        dstl.write(run, self.dir / "a.dstl")
        raw = (self.dir / "a.dstl").read_bytes()
        (self.dir / "b.dstl").write_bytes(raw[:-7])
        self.assertEqual(len(dstl.read(self.dir / "b.dstl").data), 9)

    def test_rejects_other_files(self):
        (self.dir / "x.dstl").write_bytes(b"NOPE" + bytes(32))
        with self.assertRaises(ValueError):
            dstl.read(self.dir / "x.dstl")

    def test_version_matches_the_game(self):
        # The game writes TelemetryFileVersion; a reader behind it refuses every new recording.
        header = pathlib.Path(__file__).resolve().parents[3] / "Source/DriveSimPhysics/Public/Sim/DSTelemetry.h"
        import re
        m = re.search(r"TelemetryFileVersion\s*=\s*(\d+)", header.read_text(encoding="utf-8"))
        self.assertIsNotNone(m)
        self.assertEqual(dstl.VERSION, int(m.group(1)))

    def test_reads_older_versions(self):
        path = self.dir / "old.dstl"
        dstl.write(synthetic_run(frames=10), path)
        raw = bytearray(path.read_bytes())
        raw[4:8] = (1).to_bytes(4, "little")
        path.write_bytes(bytes(raw))
        self.assertEqual(len(dstl.read(path).data), 10)
        raw[4:8] = (dstl.VERSION + 1).to_bytes(4, "little")
        path.write_bytes(bytes(raw))
        with self.assertRaises(ValueError):
            dstl.read(path)

    def test_wheel_accessor(self):
        run = synthetic_run(frames=5)
        self.assertEqual(list(run.wheel("Fz").columns), ["FL", "FR", "RL", "RR"])

    def test_compare_against_reference(self):
        run = synthetic_run()  # 3 s, speed = 20 t + 0.1
        ref = {"checks": [
            {"test": "peak", "channel": "Speed", "reduce": "max", "target": 60.0, "tolerance": 0.2},
            {"test": "at 1 s", "channel": "Speed", "reduce": "at", "time": 1.0, "target": 20.1, "tolerance_pct": 1},
            {"test": "window mean", "channel": "Speed", "reduce": "mean", "window": [0.0, 1.0], "target": 10.1, "tolerance": 0.05},
            {"test": "too strict", "channel": "Speed", "reduce": "last", "target": 10.0, "tolerance": 1.0},
        ]}
        rows = report_card.compare(run, ref)
        self.assertEqual([r["pass"] for r in rows], [True, True, True, False])

    def test_compare_reads_yaml(self):
        (self.dir / "ref.yaml").write_text(
            "checks:\n  - {test: peak, channel: Speed, reduce: max, target: 60.0, tolerance: 0.2, unit: km/h}\n")
        rows = report_card.compare(synthetic_run(), self.dir / "ref.yaml")
        self.assertTrue(rows[0]["pass"])
        self.assertEqual(rows[0]["unit"], "km/h")

    def test_plot_writes_png(self):
        out = plot_run.plot(synthetic_run(), self.dir / "run.png")
        self.assertTrue(out.exists())
        self.assertGreater(out.stat().st_size, 10_000)


if __name__ == "__main__":
    unittest.main()
