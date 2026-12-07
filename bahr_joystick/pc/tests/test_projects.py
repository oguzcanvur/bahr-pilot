import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from projects import Project, read_points, slugify  # noqa: E402

CSV = ("n,gnss_unix,lat,lon,fix,sats,depth_m,depth_corr_m,roll,pitch,heading,line\n"
       "1,1796474874.7,39.89070117,32.7385731,SINGLE,33,2.3,2.298,-2.2,1.46,67.6,1\n"
       "2,1796474875.7,39.89070500,32.7385800,SINGLE,33,,,-2.2,1.46,67.6,1\n")


class ProjectTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = self.tmp.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_slugify_turkish(self):
        self.assertEqual(slugify("Gölet 1 – Şişli"), "golet-1-sisli")
        self.assertEqual(slugify("???"), "calisma")

    def test_create_list_and_unique_folders(self):
        a = Project.create("Gölet 1", self.root)
        b = Project.create("Gölet 1", self.root)
        self.assertNotEqual(a.dir, b.dir)
        self.assertEqual({p.name for p in Project.list(self.root)}, {"Gölet 1"})
        self.assertEqual(len(Project.list(self.root)), 2)
        with self.assertRaises(ValueError):
            Project.create("  ", self.root)

    def test_plan_and_runs_persist(self):
        p = Project.create("Havuz", self.root)
        plan = {"bahr_plan": 1, "corners": [[39.0, 32.0], [39.1, 32.0], [39.1, 32.1]], "lines": [], "lanes": [1, 2]}
        self.assertTrue(p.set_plan(plan))
        self.assertFalse(p.set_plan(dict(plan)))         # ayni plan: yeniden yazma yok
        p.add_run("gorev-20261206-101010")
        p.add_run("gorev-20261206-101010")                # ayni sefer iki kez eklenmez
        with open(os.path.join(p.runs_dir, "gorev-20261206-101010.csv"), "w", encoding="utf-8") as f:
            f.write(CSV)
        q = Project(p.dir)                                 # diskten yeniden ac
        self.assertEqual(q.plan["corners"], plan["corners"])
        runs = q.runs()
        self.assertEqual(len(runs), 1)
        self.assertEqual(runs[0]["count"], 2)
        s = q.summary()
        self.assertEqual((s["runs"], s["points"], s["lines"], s["has_plan"]), (1, 2, 2, True))

    def test_import_old_csv_keeps_source_and_uses_mission_time(self):
        src = os.path.join(self.root, "gorev-20261105-145134.csv")
        with open(src, "w", encoding="utf-8") as f:
            f.write(CSV)
        p = Project.create("Göl", os.path.join(self.root, "projects"))
        rid = p.import_csv(src)
        rid2 = p.import_csv(src)
        self.assertNotEqual(rid, rid2)
        self.assertTrue(os.path.exists(src))
        runs = p.runs()
        self.assertEqual(runs[0]["started"], "2026-11-05 14:51:34")
        self.assertTrue(runs[0]["imported"])
        pts = read_points(runs[0]["csv"])
        self.assertEqual(len(pts), 2)
        self.assertAlmostEqual(pts[0]["depth_m"], 2.3)
        self.assertIsNone(pts[1]["depth_m"])

    def test_broken_project_skipped(self):
        os.makedirs(os.path.join(self.root, "bozuk"))
        with open(os.path.join(self.root, "bozuk", "project.json"), "w") as f:
            f.write("{")
        Project.create("İyi", self.root)
        self.assertEqual([p.name for p in Project.list(self.root)], ["İyi"])


if __name__ == "__main__":
    unittest.main()
