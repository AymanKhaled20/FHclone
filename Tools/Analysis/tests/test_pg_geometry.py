"""Unit tests for the proving-ground mesh generator. Run: py -3 -m unittest discover -s Tools/Analysis/tests"""
import math
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "World"))
import pg_geometry as pg  # noqa: E402


class PgGeometryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.layout = pg.load_layout()

    def top_height(self, mesh, x, y, tol=0.06):
        """Highest vertex height near (x, y) — the surface a wheel would see."""
        zs = [vz for vx, vy, vz in mesh.verts if abs(vx - x) <= tol and abs(vy - y) <= tol and vz > pg.SKIRT_Z]
        self.assertTrue(zs, f"no vertex near ({x}, {y})")
        return max(zs)

    def test_washboard_peak_to_peak_and_wavelength(self):
        a, amp, wl = 250.0, 0.05, 1.0
        self.assertAlmostEqual(pg.washboard(a, a, amp, wl), 0.0)
        self.assertAlmostEqual(pg.washboard(a + wl / 2, a, amp, wl), amp)
        self.assertAlmostEqual(pg.washboard(a + 3 * wl, a, amp, wl), 0.0, places=12)

    def test_bump_lane_features(self):
        lane = pg.bump_lane(self.layout)
        yc = self.layout["bump_track"]["lane"]["y"]
        self.assertAlmostEqual(self.top_height(lane, 200.0, yc - 3.0), pg.LANE_BASE)
        self.assertAlmostEqual(self.top_height(lane, 250.5, yc - 3.0, tol=0.01), pg.LANE_BASE + 0.05, places=6)
        self.assertAlmostEqual(self.top_height(lane, 590.0, yc - 3.0, tol=0.01), pg.LANE_BASE + 0.10, places=6)
        self.assertAlmostEqual(self.top_height(lane, 850.0, yc - 3.0, tol=0.01), pg.LANE_BASE + 0.05, places=6)
        (_, _, zmin), _ = lane.bounds()
        self.assertEqual(zmin, pg.SKIRT_Z)
        pothole_floor = min(vz for vx, vy, vz in lane.verts if 420 <= vx <= 520 and vz > pg.SKIRT_Z)
        self.assertAlmostEqual(pothole_floor, pg.LANE_BASE - 0.08, delta=0.005)

    def test_oval_banking(self):
        ov = self.layout["oval"]
        m = pg.banked_ring(*ov["centre"], ov["radius"], ov["width"], ov["bank_deg"], ov["segments"])
        top = [v for v in m.verts if v[2] > pg.SKIRT_Z]
        cx, cy = ov["centre"]
        inner = min(top, key=lambda v: math.hypot(v[0] - cx, v[1] - cy))
        outer = max(top, key=lambda v: math.hypot(v[0] - cx, v[1] - cy))
        rise = outer[2] - inner[2]
        run = math.hypot(outer[0] - cx, outer[1] - cy) - math.hypot(inner[0] - cx, inner[1] - cy)
        self.assertAlmostEqual(math.degrees(math.atan2(rise, run)), ov["bank_deg"], places=6)
        self.assertAlmostEqual(run, ov["width"], places=6)

    def test_hill_grade(self):
        hl = self.layout["hill"]
        x0 = hl["x"]
        self.assertAlmostEqual(pg.hill_height(x0 + 25, x0, hl["grade"], hl["length"], hl["plateau"]), 5.0)
        self.assertAlmostEqual(pg.hill_height(x0 + 60, x0, hl["grade"], hl["length"], hl["plateau"]), 10.0)
        self.assertAlmostEqual(pg.hill_height(x0 + 120, x0, hl["grade"], hl["length"], hl["plateau"]), 0.0)

    def test_jump_ramp_angle(self):
        r = self.layout["ramp"]
        m = pg.jump_ramp(self.layout)
        lip = max(m.verts, key=lambda v: v[2])
        self.assertAlmostEqual(math.degrees(math.atan2(lip[2], lip[0] - r["x"])), r["angle_deg"], places=6)

    def test_skidpad_is_200_ft(self):
        self.assertAlmostEqual(self.layout["skidpad"]["path_radius"] * 2 / 0.3048, 200.0, places=6)

    def test_lane_change_widths_and_offset(self):
        lc = self.layout["lane_change"]
        w = lc["vehicle_width"]
        cones = pg.lane_change_cones(self.layout)
        x0 = lc["start_x"]
        first = sorted(y for x, y in cones if abs(x - x0) < 1e-9)
        self.assertAlmostEqual(first[1] - first[0], 1.1 * w + 0.25)
        x3 = x0 + 15 + 30
        third = sorted(y for x, y in cones if abs(x - x3) < 1e-9)
        self.assertAlmostEqual(third[1] - third[0], w + 1.0)
        self.assertAlmostEqual(first[1] - third[1], 3.5)  # right boundaries 3.5 m apart, lane 3 to the left
        centre = pg.lane_change_centreline(self.layout)
        self.assertEqual(len(centre), 8)

    def test_slalom_cones(self):
        cones = pg.slalom_cones(self.layout)
        self.assertEqual(len(cones), 6)
        self.assertAlmostEqual(cones[1][0] - cones[0][0], 18.0)

    def test_all_shaped_meshes_build_and_export(self):
        meshes = pg.shaped_meshes(self.layout)
        with tempfile.TemporaryDirectory() as tmp:
            for name, (mesh, _surface, _collide) in meshes.items():
                with self.subTest(name=name):
                    self.assertGreater(len(mesh.tris), 0)
                    # One-sided collision: the walkable surface must face up.
                    up = sum(pg._signed_area_xy(mesh.verts, t) for t in mesh.tris
                             if all(mesh.verts[k][2] > pg.SKIRT_Z for k in t))
                    self.assertGreater(up, 0.0)
                    for a, b, c in mesh.tris:
                        self.assertTrue(max(a, b, c) < len(mesh.verts))
                    path = pathlib.Path(tmp) / f"{name}.obj"
                    pg.write_obj(mesh, path)
                    lines = path.read_text(encoding="ascii").splitlines()
                    self.assertEqual(sum(l.startswith("v ") for l in lines), len(mesh.verts))
                    self.assertEqual(sum(l.startswith("f ") for l in lines), len(mesh.tris))

    def test_obj_mirrors_y_in_centimetres(self):
        m = pg.Mesh()
        m.verts = [(1.0, 2.0, 3.0), (2.0, 2.0, 3.0), (1.0, 3.0, 3.0)]
        m.tris = [(0, 1, 2)]
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "t.obj"
            pg.write_obj(m, path)
            lines = path.read_text(encoding="ascii").splitlines()
        self.assertIn("v 100.000 -200.000 300.000", lines)
        self.assertIn("f 1/1 3/3 2/2", lines)


if __name__ == "__main__":
    unittest.main()
