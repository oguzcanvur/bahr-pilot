import csv
import gzip
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from session_log import TELEMETRY_FIELDS, SessionLog  # noqa: E402

ST = {"armed": False, "note": "", "left_us": 1485, "right_us": 1485, "mode": "pwm", "limit": 1.0,
      "gnss": {"link": True, "pos": {"type": "NARROW_INT", "lat": 39.8320001, "lon": 32.833, "hgt": 850.0,
                                     "lat_std": 0.02, "lon_std": 0.03, "sats_used": 29, "gps_unix": 1793878307.4},
               "hdg": {"type": "NARROW_INT", "heading": 332.36, "hdg_std": 0.4}},
      "heading": {"deg": 152.36, "src": "gnss"},
      "imu": {"yaw": 80.6, "pitch": 1.2, "roll": -0.6, "gz": 0.1, "age": 0.02},
      "depth": {"depth": 4.37, "depth_age": 0.1, "temp": 15.1, "link": True},
      "hh": {"state": "kapali"}, "nav": {"active": False},
      "mission": {"id": None, "state": "yok", "line": 0, "running": False, "fault": "", "block": ""},
      "survey": None}
CTX = {"link_hz": 10, "cmd_arm": False, "cmd_thr": 0.0, "cmd_yaw": 0.0, "cmd_hh": False, "drive_mode": "MANUEL"}


class SessionLogTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.t = [1793878307.0]
        self.log = SessionLog(self.tmp.name, {"host": "10.43.0.1"}, clock=lambda: self.t[0])

    def tearDown(self):
        self.log.close()
        self.tmp.cleanup()

    def events(self):
        self.log.close()
        with open(os.path.join(self.log.dir, "events.csv"), encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def test_telemetry_row_and_raw(self):
        self.log.status(ST, CTX)
        self.log.close()
        with open(os.path.join(self.log.dir, "telemetry.csv"), encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(list(rows[0].keys()), list(TELEMETRY_FIELDS))
        r = rows[0]
        self.assertEqual((r["fix"], r["sats"], r["bow_hdg"], r["depth"], r["pos_std"]),
                         ("NARROW_INT", "29", "152.36", "4.37", "0.03"))
        with gzip.open(os.path.join(self.log.dir, "status.jsonl.gz"), "rt", encoding="utf-8") as f:
            raw = [json.loads(line) for line in f]
        self.assertEqual(raw[0]["st"]["gnss"]["pos"]["sats_used"], 29)
        meta = json.load(open(os.path.join(self.log.dir, "meta.json"), encoding="utf-8"))
        self.assertEqual(meta["host"], "10.43.0.1")

    def test_pi_changes_become_events(self):
        self.log.watch_pi(None)                 # baglanti yok
        self.log.watch_pi(ST)                   # baglandi
        self.log.watch_pi(ST)                   # degisiklik yok -> olay yok
        armed = dict(ST, armed=True, note="")
        self.log.watch_pi(armed)
        kinds = [e["kind"] for e in self.events()]
        self.assertEqual(kinds.count("baglandi"), 1)
        self.assertEqual(kinds.count("armed"), 1)
        self.assertNotIn("depth_found", kinds)

    def test_gui_changes_become_events(self):
        self.log.watch_gui({"arm_istegi": False, "rtl": False})
        self.log.watch_gui({"arm_istegi": True, "rtl": False})
        self.log.event("gui", "disarm", {"neden": "Boşluk"})
        ev = self.events()
        arm = [e for e in ev if e["kind"] == "arm_istegi"][0]
        self.assertEqual(json.loads(arm["detail"]), {"once": False, "simdi": True})
        self.assertIn("Boşluk", [json.loads(e["detail"]).get("neden") for e in ev if e["kind"] == "disarm"])

    def test_disk_error_disables_log_without_raising(self):
        self.log._tf.close()  # yazilamaz hale getir
        self.log.status(ST, CTX)
        self.assertFalse(self.log.ok)
        self.assertIn("ValueError", self.log.error)
        self.log.status(ST, CTX)  # ikinci kez de sessizce gecer

    def test_two_sessions_same_second_get_separate_folders(self):
        other = SessionLog(self.tmp.name, {}, clock=lambda: self.t[0])
        self.assertNotEqual(other.dir, self.log.dir)
        other.close()


if __name__ == "__main__":
    unittest.main()
