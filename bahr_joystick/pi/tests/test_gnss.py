import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from gnss_reader import crc_ok, gps_unix, parse  # noqa: E402

# 2026-10-29'da modulden okunan gercek satirlar (uydu yokken)
BESTPOS = ('#BESTPOSA,COM4,0,100.0,UNKNOWN,1356,288.200,00000000,0000,784;INSUFFICIENT_OBS,NONE,'
           '0.00000000000,0.00000000000,0.0000,0.0000,WGS84,0.0000,0.0000,0.0000,"",0.000,0.003,'
           '0,0,0,0,00,00,30,37*b772caae')
HEADING = ('#HEADINGA,COM4,0,100.0,UNKNOWN,1356,288.000,00000000,0000,784;SOL_COMPUTED,NONE,'
           '0.000000000,0.000000000,0.000000000,0.0,0.000000000,0.000000000,"0",0,0,0,0,0,00,30,37*0e796d21')


class GnssTest(unittest.TestCase):
    def test_crc_on_real_lines(self):
        self.assertTrue(crc_ok(BESTPOS))
        self.assertTrue(crc_ok(HEADING))

    def test_crc_rejects_changed_line(self):
        self.assertFalse(crc_ok(BESTPOS.replace("WGS84", "WGS85")))
        self.assertEqual(parse(BESTPOS.replace("WGS84", "WGS85")), {})

    def test_parse_bestpos(self):
        p = parse(BESTPOS)
        self.assertEqual((p["msg"], p["sol"], p["type"]), ("pos", "INSUFFICIENT_OBS", "NONE"))
        self.assertEqual((p["sats_tracked"], p["sats_used"]), (0, 0))

    def test_parse_heading(self):
        h = parse(HEADING)
        self.assertEqual((h["msg"], h["sol"], h["type"], h["heading"]), ("hdg", "SOL_COMPUTED", "NONE", 0.0))

    def test_gps_time(self):
        self.assertIsNone(parse(BESTPOS)["gps_unix"])  # UNKNOWN, hafta 1356: alici saati bilmiyor
        # 2026-11-03 12:00:00 UTC = GPS hafta 2443, 216018 sn (18 sn artik saniye)
        self.assertEqual(gps_unix(["BESTPOSA", "COM4", "0", "80.0", "FINESTEERING", "2443", "216018.000"]),
                         1793707200.0)

    def test_nmea_ignored(self):
        self.assertEqual(parse("$GPGGA,,,,,,,,,,,,,,*56"), {})


if __name__ == "__main__":
    unittest.main()
