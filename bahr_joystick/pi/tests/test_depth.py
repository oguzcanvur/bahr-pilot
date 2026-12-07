import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from depth_reader import nmea_ok, parse  # noqa: E402


def with_cs(body):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


class NmeaTest(unittest.TestCase):
    def test_real_lines_from_echomap(self):
        # 2026-10-28'de echoMAP'ten okunan gercek satirlar (dip yokken)
        self.assertTrue(nmea_ok("$SDDPT,,,*7B"))
        self.assertTrue(nmea_ok("$SDMTW,21.06,C*31"))
        self.assertEqual(parse("$SDDPT,,,*7B"), {})
        self.assertEqual(parse("$SDDBT,,f,,M,,F*28"), {})
        self.assertEqual(parse("$SDMTW,21.06,C*31"), {"temp": 21.06})

    def test_bad_checksum_ignored(self):
        self.assertEqual(parse("$SDMTW,21.06,C*30"), {})

    def test_dpt_with_offset(self):
        self.assertEqual(parse(with_cs("SDDPT,4.20,0.30,")), {"depth": 4.5, "src": "DPT"})

    def test_dbt_meters(self):
        self.assertEqual(parse(with_cs("SDDBT,13.8,f,4.2,M,2.3,F")), {"depth": 4.2, "src": "DBT"})


if __name__ == "__main__":
    unittest.main()
