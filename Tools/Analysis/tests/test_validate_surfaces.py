"""Unit tests for the surface table validator and the material mapping. Run: py -3 -m unittest discover -s Tools/Analysis/tests"""
import copy
import json
import pathlib
import sys
import unittest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent / "Editor"))
import ds_surfaces  # noqa: E402
import validate_surfaces as vs  # noqa: E402

LAYOUT = vs.ROOT / "Data" / "ProvingGround" / "layout.json"


class ValidateSurfacesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = vs.load()

    def assert_invalid(self, data, fragment):
        errors = vs.validate(data)
        self.assertTrue(any(fragment in e for e in errors), f"expected an error containing {fragment!r}, got {errors}")

    def broken(self):
        return copy.deepcopy(self.data)

    def test_reference_file_is_valid(self):
        self.assertEqual(vs.validate(self.data), [])

    def test_default_is_dry_asphalt(self):
        first = self.data["surfaces"][0]
        self.assertEqual(first["id"], "asphalt")
        self.assertEqual(first["mu"], 1.0)

    def test_plan_table(self):
        # Plans/PhasePlans/Phase-03-Tyres-Contact.md 3.5 starting values: (dry mu, added rolling resistance).
        plan = {"asphalt": (1.00, 0), "asphalt_worn": (0.90, 0), "concrete": (0.95, 0), "cobblestone": (0.80, 0.003),
                "painted_line": (0.85, 0), "gravel": (0.60, 0.02), "dirt": (0.55, 0.015), "grass": (0.40, 0.03),
                "sand": (0.45, 0.08), "snow": (0.25, 0.02), "ice": (0.10, 0)}
        by_id = {s["id"]: s for s in self.data["surfaces"]}
        for sid, (mu, crr) in plan.items():
            self.assertEqual(by_id[sid]["mu"], mu, sid)
            self.assertEqual(by_id[sid]["rollingResistance"], crr, sid)
        self.assertEqual(by_id["asphalt"]["muWet"], 0.65)
        self.assertEqual(by_id["painted_line"]["muWet"], 0.45)
        self.assertEqual(by_id["grass"]["muWet"], 0.25)

    def test_duplicate_id_is_rejected(self):
        d = self.broken()
        d["surfaces"].append(copy.deepcopy(d["surfaces"][0]))
        self.assert_invalid(d, "duplicate")

    def test_out_of_range_is_rejected(self):
        d = self.broken()
        d["surfaces"][1]["mu"] = 2.5
        self.assert_invalid(d, "outside")
        d = self.broken()
        d["surfaces"][1]["roughness"]["wavelength"] = 0.0
        self.assert_invalid(d, "roughness")

    def test_missing_fields_are_rejected(self):
        d = self.broken()
        del d["surfaces"][2]["rollingResistance"]
        self.assert_invalid(d, "rollingResistance")
        d = self.broken()
        del d["surfaces"][2]["mu"]
        d["surfaces"][2]["muX"] = 0.9
        self.assert_invalid(d, "missing 'mu'")
        self.assert_invalid({"surfaces": []}, "no 'surfaces'")

    def test_material_mapping_uses_known_surfaces(self):
        known = set(vs.ids(self.data))
        for key, (sid, wetness, depth) in ds_surfaces.PG_SURFACES.items():
            self.assertIn(sid, known, key)
            self.assertTrue(0.0 <= wetness <= 1.0, key)
            self.assertTrue(0.0 <= depth <= 0.1, key)

    def test_every_layout_surface_is_mapped(self):
        with open(LAYOUT, encoding="utf-8") as f:
            layout = json.load(f)
        used = {p["surface"] for p in layout["surfaces"]["pads"]} | {layout["straight"]["runoff"]["surface"]}
        for key in used:
            self.assertIn(key, ds_surfaces.PG_SURFACES)

    def test_flooded_strip_aquaplanes_and_wet_pad_does_not(self):
        by_id = {s["id"]: s for s in self.data["surfaces"]}
        cap = by_id["asphalt"]["waterDepthCapacity"]
        self.assertGreater(ds_surfaces.PG_SURFACES["asphalt_flooded"][2] - cap, 0.3 * 0.008 + 0.0025,
                           "the flooded strip is deep enough for Horne's speed on a new tread")
        self.assertLessEqual(ds_surfaces.PG_SURFACES["asphalt_wet"][2], cap, "the wet pad holds its water in the texture")


if __name__ == "__main__":
    unittest.main()
