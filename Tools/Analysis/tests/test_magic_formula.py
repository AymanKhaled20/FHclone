"""The Python MF 6.1 model and its reference points. Run: py -3 -m unittest discover -s Tools/Analysis/tests"""
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import magic_formula as mf  # noqa: E402


class MagicFormulaTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p = mf.load_tir()
        cls.fz0 = cls.p["FNOMIN"]

    def test_reference_files_are_up_to_date(self):
        tirs = sorted(mf.TYRES.glob("*.tir"))
        self.assertTrue(tirs)
        for tir in tirs:
            path = mf.reference_path(tir)
            self.assertTrue(path.exists(), f"{path.name} missing: run py -3 Tools/Analysis/magic_formula.py --reference")
            self.assertEqual(path.read_text(encoding="utf-8"), mf.reference_text(tir),
                             f"{path.name} is stale: run py -3 Tools/Analysis/magic_formula.py --reference")

    def test_analytic_values_at_nominal_load(self):
        # Hand-derived from the .tir at Fz = FNOMIN, gamma = 0, p = NOMPRES: dfz = dpi = 0.
        r = mf.evaluate(self.p, self.fz0, 0.0, 0.0, vx=20.0)
        self.assertAlmostEqual(r["Kxk"], self.p["PKX1"] * self.fz0, places=6)
        self.assertAlmostEqual(r["mux"], self.p["PDX1"], places=12)
        self.assertAlmostEqual(r["muy"], self.p["PDY1"], places=12)
        kya = self.p["PKY1"] * self.fz0 * math.sin(self.p["PKY4"] * math.atan(1.0 / self.p["PKY2"]))
        self.assertAlmostEqual(r["Kya"], kya, places=6)
        # Fx at zero slip is SVx plus the curve at the SHx shift.
        self.assertAlmostEqual(r["Fx"], -64.28, delta=0.05)

    def test_relaxation_lengths(self):
        # At FNOMIN and NOMPRES dfz = dpi = 0, so C is the .tir value; sigma = K / C grows with load.
        r = mf.relaxation(self.p, self.fz0)
        self.assertAlmostEqual(r["Cx"], self.p["LONGITUDINAL_STIFFNESS"], places=6)
        self.assertAlmostEqual(r["Cy"], self.p["LATERAL_STIFFNESS"], places=6)
        self.assertAlmostEqual(r["sigma_y"], abs(mf.evaluate(self.p, self.fz0, 0.0, 0.0)["Kya"]) / r["Cy"], places=12)
        self.assertTrue(0.3 <= r["sigma_y"] <= 0.8, r["sigma_y"])
        self.assertLess(mf.relaxation(self.p, 3000.0)["sigma_y"], r["sigma_y"])

    def test_peak_is_d_plus_sv(self):
        r0 = mf.evaluate(self.p, self.fz0, 0.0, 0.0)
        svx = self.fz0 * self.p["PVX1"]
        peak = max(mf.evaluate(self.p, self.fz0, k / 10000.0, 0.0)["Fx"] for k in range(0, 3000))
        self.assertAlmostEqual(peak, r0["mux"] * self.fz0 + svx, delta=1.0)

    def test_load_range_is_clamped_and_scaled(self):
        fzmax = self.p["FZMAX"]
        a = mf.evaluate(self.p, fzmax, 0.05, 0.02)
        b = mf.evaluate(self.p, 2.0 * fzmax, 0.05, 0.02)
        self.assertAlmostEqual(b["Fx"], 2.0 * a["Fx"], places=6)
        self.assertGreater(b["Kxk"], 0.0)

    def test_rest_has_no_offset_forces(self):
        r = mf.evaluate(self.p, self.fz0, 0.0, 0.0, vx=0.0)
        self.assertEqual(r["Fx"], 0.0)
        self.assertEqual(r["Fy"], 0.0)



class DerivedTyresTest(unittest.TestCase):
    def test_derived_files_are_up_to_date(self):
        import derive_tyres as dt
        for path, text in dt.build().items():
            self.assertTrue(path.exists(), f"{path.name} missing: run py -3 Tools/Analysis/derive_tyres.py")
            self.assertEqual(path.read_text(encoding="utf-8").replace("\r\n", "\n"), text.replace("\r\n", "\n"),
                             f"{path.name} is stale: run py -3 Tools/Analysis/derive_tyres.py")

    def test_derived_dimensions_follow_the_tyre_size(self):
        import derive_tyres as dt
        front = mf.parse_tir(next(t for p, t in dt.build().items() if "front" in p.name))
        self.assertAlmostEqual(front["UNLOADED_RADIUS"], 0.235 * 0.40 + 19 * 0.0254 / 2, places=4)
        self.assertAlmostEqual(front["FNOMIN"], 6752 * 235 / 255, delta=1.0)


if __name__ == "__main__":
    unittest.main()
