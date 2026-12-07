import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from survey_plan import EARTH_R, plan_survey, polygon_area_m2  # noqa: E402

LAT0, LON0 = 39.0, 32.0


def off(n, e):
    return (LAT0 + math.degrees(n / EARTH_R), LON0 + math.degrees(e / (EARTH_R * math.cos(math.radians(LAT0)))))


def local(p):
    return (math.radians(p[1] - LON0) * EARTH_R * math.cos(math.radians(LAT0)), math.radians(p[0] - LAT0) * EARTH_R)


def inside(pt, poly):
    x, y = local(pt)
    xy = [local(p) for p in poly]
    c = False
    for i in range(len(xy)):
        (x1, y1), (x2, y2) = xy[i - 1], xy[i]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


class SurveyPlanTest(unittest.TestCase):
    RECT = [off(0, 0), off(0, 100), off(40, 100), off(40, 0)]  # 100 m dogu-bati x 40 m

    def test_area(self):
        self.assertAlmostEqual(polygon_area_m2(self.RECT), 4000, delta=5)

    def test_rectangle_lines_follow_long_edge(self):
        plan = plan_survey(self.RECT, 10)
        self.assertEqual(plan["line_count"], 4)          # 5, 15, 25, 35 m
        self.assertAlmostEqual(plan["bearing"], 90, delta=0.5)
        for p, q in plan["lines"]:
            self.assertAlmostEqual(local(p)[1], local(q)[1], delta=0.05)   # hat dogu-bati
            self.assertAlmostEqual(abs(local(p)[0] - local(q)[0]), 90, delta=0.5)  # 100 - 2*5 pay

    def test_spacing_between_lines(self):
        plan = plan_survey(self.RECT, 10)
        ys = sorted(local(ln[0])[1] for ln in plan["lines"])
        for a, b in zip(ys, ys[1:]):
            self.assertAlmostEqual(b - a, 10, delta=0.05)

    def test_boustrophedon_alternates_direction(self):
        plan = plan_survey(self.RECT, 10)
        d = [local(q)[0] - local(p)[0] for p, q in plan["lines"]]
        self.assertTrue(all(d[i] * d[i + 1] < 0 for i in range(len(d) - 1)))

    def test_waypoints_inside_irregular_polygon(self):
        poly = [off(0, 0), off(10, 80), off(60, 70), off(50, -10)]
        plan = plan_survey(poly, 7)
        self.assertGreater(plan["line_count"], 4)
        for p in plan["waypoints"]:
            self.assertTrue(inside(p, poly), p)

    def test_concave_polygon_splits_lines(self):
        u = [off(0, 0), off(0, 60), off(40, 60), off(40, 40), off(10, 40), off(10, 20), off(40, 20), off(40, 0)]
        plan = plan_survey(u, 5, bearing_deg=90)
        for p, q in plan["lines"]:  # U'nun bosluguna (20<x<40, y>10) hat girmemeli
            mid = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
            self.assertTrue(inside(mid, u), mid)

    def test_concave_rows_do_not_zigzag_across_gap(self):
        # U alan, hatlar dogu-bati: her satirda iki parca. Satir icinde parcalar ardisik ve yakin ucla
        # baglanmali; ayni satirin parcalari arasinda alanin karsi ucuna gidip gelme olmamali.
        u = [off(0, 0), off(0, 60), off(40, 60), off(40, 40), off(10, 40), off(10, 20), off(40, 20), off(40, 0)]
        plan = plan_survey(u, 5, bearing_deg=90)
        lines = plan["lines"]
        for i in range(len(lines) - 1):  # hat sonundan sonrakinin basina gecis, alan genisligini asmamali
            self.assertLess(math.dist(local(lines[i][1]), local(lines[i + 1][0])), 30.0, i)
        self.assertAlmostEqual(plan["length_m"], sum(plan["line_lengths"]) + sum(plan["transit_lengths"]))

    def test_path_stats_and_remaining(self):
        from survey_plan import path_stats, remaining_m, sample_count
        plan = plan_survey(self.RECT, 10)          # 4 hat x 90 m, gecisler 10 m
        st = path_stats(plan["lines"])
        self.assertAlmostEqual(sum(st["line_lengths"]), 360, delta=1)
        self.assertAlmostEqual(sum(st["transit_lengths"]), 30, delta=0.5)
        self.assertAlmostEqual(sample_count(st["line_lengths"], 1.0), 4 * 91, delta=4)  # ~90 m hat, 1 m'de bir
        # hat 2'nin ortasinda: kalan = 45 + 10 + 90 + 10 + 90
        self.assertAlmostEqual(remaining_m(plan["lines"], 2, True, 45, 90), 245, delta=1)
        # hat 2'ye gecis yolunun yarisinda (gecis 10 m): kalan = 5 + 90 + 10 + 90 + 10 + 90
        self.assertAlmostEqual(remaining_m(plan["lines"], 2, False, 5, 10), 295, delta=1)

    # --- engel bolgeleri ---
    def _assert_avoids(self, plan, obstacles, tol=0.02):
        from survey_plan import _seg_point_dist, zone_radius
        segs = plan["segments"]
        legs = [(a, b) for a, b, *_ in segs] + [(segs[i][1], segs[i + 1][0]) for i in range(len(segs) - 1)]
        for ob in obstacles:
            c = local((ob[0], ob[1]))
            for a, b in legs:
                d = _seg_point_dist(c, local(a), local(b))
                self.assertGreaterEqual(d, zone_radius(ob) - tol, (ob, a, b, d))

    def test_obstacle_splits_lanes_and_detours(self):
        ob = (*off(20, 50), 2.0, 2.0)                 # alanin ortasinda, 2 m + SINGLE payi 2 m
        plan = plan_survey(self.RECT, 5, obstacles=[ob])
        free = plan_survey(self.RECT, 5)
        self.assertGreater(plan["line_count"], free["line_count"])   # bazi hatlar ikiye bolundu
        self.assertEqual(plan["lane_count"], free["lane_count"])     # hat (satir) sayisi ayni
        self.assertTrue(any(not rec for _, _, rec, _ in plan["segments"]))  # dolanma parcalari var
        self.assertGreater(plan["length_m"], free["length_m"])
        self._assert_avoids(plan, [ob])
        # olcum yapilan parcalar bolgeye hic girmez, dolanma parcalari olcum yapmaz
        for a, b, rec, lane in plan["segments"]:
            self.assertIn(lane, range(1, plan["lane_count"] + 1))

    def test_overlapping_obstacles(self):
        obs = [(*off(20, 48), 1.0, 2.0), (*off(22, 53), 2.0, 2.0), (*off(10, 20), 3.0, 0.5)]
        plan = plan_survey(self.RECT, 4, obstacles=obs)
        self._assert_avoids(plan, obs)

    def test_obstacle_outside_area_changes_nothing(self):
        far = (*off(200, 200), 2.0, 2.0)
        a, b = plan_survey(self.RECT, 5), plan_survey(self.RECT, 5, obstacles=[far])
        self.assertEqual(a["lines"], b["lines"])
        self.assertTrue(all(rec for _, _, rec, _ in b["segments"]))

    def test_gnss_margin(self):
        from survey_plan import gnss_margin
        self.assertEqual(gnss_margin("NARROW_INT"), 0.5)
        self.assertEqual(gnss_margin("NARROW_FLOAT"), 1.0)
        self.assertEqual(gnss_margin("SINGLE"), 2.0)
        self.assertEqual(gnss_margin(None), 2.0)

    # --- U donusleri (bahr-gcs gibi) ---
    def test_u_turn_is_semicircle_not_loop(self):
        # 2026-12-06 hata: hat araligi = donus capi (6 = 2 x 3) iken yuvarlama yuzunden tam halka ciziliyordu
        for radius, spacing in ((3.0, 6), (2.0, 6), (2.5, 5)):
            plan = plan_survey(self.RECT, spacing, turn_radius=radius)
            segs, kinds = plan["segments"], plan["kinds"]
            self.assertIn("turn", kinds)
            # her donus: art arda "turn" parcalarinin toplam uzunlugu ~ yarim daire (pi * aralik/2), halka degil
            i = 0
            while i < len(segs):
                if kinds[i] != "turn":
                    i += 1
                    continue
                j, L = i, 0.0
                while j < len(segs) and kinds[j] == "turn":
                    L += math.dist(local(segs[j][0]), local(segs[j][1]))
                    j += 1
                self.assertLess(L, math.pi * spacing / 2 + 2.0, (radius, spacing, L))
                self.assertGreater(L, spacing, (radius, spacing, L))
                i = j

    def test_turns_do_not_enter_obstacles_and_steps_cover_route(self):
        ob = (*off(37, 96), 1.0, 0.5)  # sag kenarda, donusun uzerinde
        plan = plan_survey(self.RECT, 6, turn_radius=3.0, obstacles=[ob])
        self._assert_avoids(plan, [ob])
        steps = plan["steps"]
        self.assertEqual(steps[0]["kind"], "start")
        self.assertEqual(steps[-1]["kind"], "end")
        covered = set()
        for s in steps:
            if s["kind"] not in ("start", "transit", "end"):
                covered.update(range(s["seg"][0], s["seg"][1] + 1))
        self.assertEqual(covered, set(range(len(plan["segments"]))))
        self.assertEqual(len(plan["route"]), 2 * sum(1 for s in plan["segments"] if s[2]))
        from survey_plan import step_index
        k = step_index(steps, 1, "line")
        self.assertEqual(steps[k]["kind"], "line")

    def test_turn_radius_zero_keeps_old_pivot_behaviour(self):
        plan = plan_survey(self.RECT, 10, turn_radius=0.0)
        self.assertNotIn("turn", plan["kinds"])
        self.assertEqual(plan["turn_overshoot_m"], 0.0)

    def test_overshoot_warning_when_radius_too_big(self):
        plan = plan_survey(self.RECT, 6, turn_radius=5.0)
        self.assertGreater(plan["turn_overshoot_m"], 5.0)

    def test_nearest_on_route(self):
        from survey_plan import nearest_on_route
        plan = plan_survey(self.RECT, 10)            # hat 1: kuzey 5, dogu 5 -> 95 (ya da tersi)
        segs = plan["segments"]
        a, b = segs[0][0], segs[0][1]
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        click = (mid[0] + math.degrees(2.0 / EARTH_R), mid[1])  # hattin 2 m kuzeyi
        k, along, d, p = nearest_on_route(segs, click)
        self.assertEqual(k, 0)
        self.assertAlmostEqual(along, 45, delta=0.5)
        self.assertAlmostEqual(d, 2.0, delta=0.05)
        self.assertLess(math.dist(local(p), local(mid)), 0.05)
        self.assertIsNone(nearest_on_route([], click))

    def test_bad_input(self):
        with self.assertRaises(ValueError):
            plan_survey(self.RECT[:2], 10)
        with self.assertRaises(ValueError):
            plan_survey(self.RECT, 0)


if __name__ == "__main__":
    unittest.main()
