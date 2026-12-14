"""Unit tests for the vehicle reference-data validator. Run: py -3 -m unittest discover -s Tools/Analysis/tests"""
import copy
import json
import math
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import validate_vehicle as vv  # noqa: E402

CAR = vv.VEHICLES / "porsche_911_carrera_992_2.json"
SHEET = vv.ROOT / "Docs" / "Reference" / "911-carrera-992-2.md"


class ValidateVehicleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.car = vv.load(CAR)

    def assert_invalid(self, data, fragment):
        errors = vv.validate(data)
        self.assertTrue(any(fragment in e for e in errors), f"expected an error containing {fragment!r}, got {errors}")

    def broken(self):
        return copy.deepcopy(self.car)

    def test_reference_file_is_valid(self):
        self.assertEqual(vv.validate(self.car), [])

    def test_missing_source_is_rejected(self):
        v = self.broken()
        del v["dimensions"]["wheelbase"]["source"]
        self.assert_invalid(v, "source")

    def test_undefined_source_key_is_rejected(self):
        v = self.broken()
        v["dimensions"]["wheelbase"]["source"] = "NOPE-2099"
        self.assert_invalid(v, "NOPE-2099")

    def test_wrong_dimension_unit_is_rejected(self):
        v = self.broken()
        v["dimensions"]["wheelbase"]["unit"] = "kg"
        self.assert_invalid(v, "kg")

    def test_unknown_unit_is_rejected(self):
        v = self.broken()
        v["dimensions"]["wheelbase"]["unit"] = "furlong"
        self.assert_invalid(v, "furlong")

    def test_out_of_range_value_is_rejected(self):
        v = self.broken()
        v["dimensions"]["wheelbase"]["value"] = 24500  # mm: a 24.5 m car
        self.assert_invalid(v, "wheelbase")

    def test_estimate_needs_a_method(self):
        v = self.broken()
        del v["estimates"]["cog_height"]["method"]
        self.assert_invalid(v, "method")

    def test_estimate_source_needs_estimate_flag(self):
        v = self.broken()
        del v["estimates"]["cog_height"]["estimate"]
        self.assert_invalid(v, "estimate")

    def test_limited_slip_differential_needs_locking_values(self):
        v = self.broken()
        v["transmission"]["differential"]["text"] = "clutch_pack"
        self.assert_invalid(v, "differential_lock_power")
        v["transmission"]["differential_lock_power"] = {"value": 22, "unit": "%", "source": "PCNA-TD-2025"}
        v["transmission"]["differential_lock_coast"] = {"value": 27, "unit": "%", "source": "PCNA-TD-2025"}
        self.assertEqual(vv.validate(v), [])
        p = vv.sim_params(v)
        self.assertEqual(p["differential_type"], "clutch_pack")
        self.assertAlmostEqual(p["differential_lock_power"], 0.22)
        self.assertAlmostEqual(p["differential_lock_coast"], 0.27)

    def test_half_shaft_estimates_reach_the_sim(self):
        p = vv.sim_params(self.car)
        self.assertEqual(p["half_shaft_stiffness"], 8000)
        self.assertEqual(p["half_shaft_damping"], 30)
        # Without them the shafts are rigid.
        v = self.broken()
        del v["estimates"]["half_shaft_stiffness"]
        del v["estimates"]["half_shaft_damping"]
        self.assertEqual(vv.validate(v), [])
        self.assertEqual(vv.sim_params(v)["half_shaft_stiffness"], 0.0)
        # Damping alone is rejected, as the sim rejects it.
        v = self.broken()
        del v["estimates"]["half_shaft_stiffness"]
        self.assert_invalid(v, "half_shaft_damping needs half_shaft_stiffness")
        # A stiffness is a torque per angle, in either unit.
        v = self.broken()
        v["estimates"]["half_shaft_stiffness"]["unit"] = "Nm"
        self.assert_invalid(v, "expected a torsional_stiffness")
        v["estimates"]["half_shaft_stiffness"].update(value=140, unit="Nm/deg")
        self.assertEqual(vv.validate(v), [])
        self.assertAlmostEqual(vv.sim_params(v)["half_shaft_stiffness"], 140 * 180 / math.pi)

    def test_suspension_estimates_reach_the_sim(self):
        p = vv.sim_params(self.car)
        self.assertEqual(p["wheel_rate"], [29000, 77000])
        self.assertEqual(p["unsprung_mass"], [42, 48])
        self.assertEqual(p["anti_roll_rate"], [26000, 13500])
        self.assertEqual(p["damper_high_speed_ratio"], 0.6)
        # Without any, the sim keeps the box car's suspension.
        v = self.broken()
        for key in [k for k in v["estimates"] if k.split("_")[0] in ("wheel", "unsprung", "damper", "bump", "anti")]:
            del v["estimates"][key]
        self.assertEqual(vv.validate(v), [])
        self.assertEqual(vv.sim_params(v)["wheel_rate"], [])
        self.assertEqual(vv.sim_params(v)["damper_high_speed_ratio"], 1.0)
        # Half a suspension is rejected.
        v = self.broken()
        del v["estimates"]["anti_roll_rate_rear"]
        self.assert_invalid(v, "suspension estimates incomplete: missing anti_roll_rate_rear")
        # A wheel rate is a force per length, in any unit.
        v = self.broken()
        v["estimates"]["wheel_rate_front"]["unit"] = "N"
        self.assert_invalid(v, "expected a stiffness")
        v["estimates"]["wheel_rate_front"].update(value=29, unit="N/mm")
        self.assertEqual(vv.validate(v), [])
        self.assertAlmostEqual(vv.sim_params(v)["wheel_rate"][0], 29000)

    def test_aero_estimates_reach_the_sim(self):
        p = vv.sim_params(self.car)
        self.assertEqual(p["lift_area"], [0.06, 0.09])
        self.assertAlmostEqual(p["spoiler_speeds"][0], 90 / 3.6)
        self.assertAlmostEqual(p["spoiler_speeds"][1], 170 / 3.6)
        self.assertEqual(p["spoiler_lift_area_rear"], [-0.05, -0.12])
        self.assertEqual(p["spoiler_drag_area"], [0.0, 0.02])
        # Without lift data: drag only.
        v = self.broken()
        for key in [k for k in v["estimates"] if k.startswith(("lift_", "spoiler_", "aero_"))]:
            del v["estimates"][key]
        self.assertEqual(vv.validate(v), [])
        self.assertEqual(vv.sim_params(v)["lift_area"], [])
        self.assertEqual(vv.sim_params(v)["aero_centre_height"], 0.0)

    def test_brake_estimates_reach_the_sim(self):
        p = vv.sim_params(self.car)
        self.assertEqual(p["brake_piston_area"], [0.00263, 0.00193])
        self.assertEqual(p["brake_radius"], [0.150, 0.150])
        self.assertAlmostEqual(p["brake_max_pressure"], 120e5)
        # Without them, the placeholder brakes.
        v = self.broken()
        for key in [k for k in v["estimates"] if k.startswith("brake_")]:
            del v["estimates"][key]
        self.assertEqual(vv.validate(v), [])
        self.assertEqual(vv.sim_params(v)["brake_piston_area"], [])
        # Half a brake system is rejected.
        v = self.broken()
        del v["estimates"]["brake_pad_mu"]
        self.assert_invalid(v, "brake estimates incomplete: missing brake_pad_mu")

    def test_unknown_differential_type_is_rejected(self):
        v = self.broken()
        v["transmission"]["differential"]["text"] = "welded"
        self.assert_invalid(v, "does not match")

    def test_missing_required_section_is_rejected(self):
        v = self.broken()
        del v["road_load"]
        self.assert_invalid(v, "road_load")

    def test_load_raises_on_invalid_file(self):
        bad = self.broken()
        bad["mass"]["kerb_eu"]["unit"] = "m"
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "bad.json"
            path.write_text(json.dumps(bad), encoding="utf-8")
            with self.assertRaises(vv.VehicleError):
                vv.load(path)

    def test_unit_conversions_round_trip(self):
        for unit in vv.UNITS:
            if unit == "mpg":
                continue
            with self.subTest(unit=unit):
                self.assertAlmostEqual(vv.from_si(vv.to_si(123.456, unit), unit), 123.456, places=9)
        self.assertAlmostEqual(vv.to_si(1, "in"), 0.0254)
        self.assertAlmostEqual(vv.to_si(1, "lb"), 0.45359237)
        self.assertAlmostEqual(vv.to_si(100, "km/h"), 27.7777777778)
        self.assertAlmostEqual(vv.to_si(1, "lbf"), 4.4482216152605)
        self.assertAlmostEqual(vv.to_si(6000, "rpm"), 200 * math.pi)

    def test_mpg_round_trip_and_inverse(self):
        self.assertAlmostEqual(vv.from_si(vv.to_si(21, "mpg"), "mpg"), 21.0)
        # 21 mpg (US) is 11.2 l/100 km.
        self.assertAlmostEqual(vv.from_si(vv.to_si(21, "mpg"), "l/100km"), 11.2010, places=3)

    def test_tyre_radius(self):
        r, w = vv.tyre_radius("235/40 ZR 19")
        self.assertAlmostEqual(r, 0.2413 + 0.094)
        self.assertAlmostEqual(w, 0.235)
        r, w = vv.tyre_radius("295/35 ZR 20")
        self.assertAlmostEqual(r, 0.254 + 0.10325)
        with self.assertRaises(ValueError):
            vv.tyre_radius("P235/40R19")

    def test_steer_angle_matches_ackermann_geometry(self):
        d, L, t = 11.2, 2.45, 1.59
        a = vv.steer_angle_from_turning_circle(d, L, t)
        outer = math.asin(L / (d / 2))
        self.assertGreater(a, outer)  # the inner wheel turns further
        self.assertLess(a, math.radians(40))

    def test_sim_params_are_plausible(self):
        p = vv.sim_params(self.car)
        self.assertAlmostEqual(p["wheelbase"], 2.45)
        self.assertEqual(p["mass_kg"], 1595)
        # Front axle share 36.4 % -> CoG 0.364 * wheelbase ahead of the rear axle.
        self.assertAlmostEqual(p["cog_x"] + p["wheelbase"] / 2, 0.364 * p["wheelbase"])
        self.assertTrue(0.55 < p["drag_area"] < 0.75)
        self.assertTrue(0.005 < p["rolling_resistance"] < 0.02)
        top = vv.predicted_top_speed(p) * 3.6
        self.assertAlmostEqual(top, 294, delta=0.05 * 294)

    def test_reference_sheet_is_up_to_date(self):
        text = SHEET.read_text(encoding="utf-8")
        start, end = text.find(vv.BEGIN), text.find(vv.END)
        self.assertGreaterEqual(start, 0)
        self.assertEqual(text[start:end + len(vv.END)], vv.markdown_tables(self.car),
                         "run: py -3 Tools/Analysis/validate_vehicle.py --markdown Docs/Reference/911-carrera-992-2.md")


if __name__ == "__main__":
    unittest.main()
