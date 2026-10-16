"""The robot manoeuvre files are up to date with their generator. Run: py -3 -m unittest discover -s Tools/Analysis/tests"""
import json
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "Tests"))
import make_manoeuvres as mm  # noqa: E402


class ManoeuvresTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.built = mm.build(mm.pg.load_layout())

    def test_files_match_generator(self):
        names = {m["name"] for m in self.built}
        on_disk = {p.stem for p in mm.OUT.glob("*.json")}
        self.assertEqual(on_disk, names, "stale manoeuvre files: run py -3 Tools/Tests/make_manoeuvres.py")
        for m in self.built:
            text = (mm.OUT / f"{m['name']}.json").read_text(encoding="utf-8")
            self.assertEqual(text, mm.render(m), f"{m['name']}.json is stale: run py -3 Tools/Tests/make_manoeuvres.py")

    def test_rendered_json_round_trips(self):
        for m in self.built:
            self.assertEqual(json.loads(mm.render(m)), json.loads(json.dumps(m)), m["name"])

    def test_phases_are_well_formed(self):
        steers = {"path", "zero"}
        drives = {"hold_kmh", "throttle", "brake", "coast", "throttle_hold"}
        untils = {"time_s", "speed_kmh_above", "speed_kmh_below", "distance_m", "laps"}
        for m in self.built:
            self.assertGreaterEqual(len(m["path"]["points"]), 2, m["name"])
            for p in m["phases"]:
                where = f"{m['name']}/{p['name']}"
                s = p.get("steer", "path")
                ok = bool({"step", "sine_dwell"} & s.keys()) if isinstance(s, dict) else s in steers
                self.assertTrue(ok, where)
                if "drive" in p:
                    self.assertEqual(len(drives & p["drive"].keys()), 1, where)
                self.assertTrue(untils & p["until"].keys(), where)
                self.assertFalse(p["until"].keys() - untils, where)


if __name__ == "__main__":
    unittest.main()
