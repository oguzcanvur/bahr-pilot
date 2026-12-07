"""Benzetim tekne: gercek boat_control.py'yi PC'de calistirir; GNSS/IMU/echoMAP yerine motor komutlariyla hareket
eden sanal tekne. Arayuzu ve otonom gidisi suya inmeden denemek icin.

kullanim:  py tools/sim_boat_server.py [olcum_klasoru] [port]
arayuz:    py pc/joystick_gui.py --host 127.0.0.1 --port 5011
"""
import math
import os
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PI_DIR = os.path.join(HERE, "..", "pi")
SURVEY_DIR = sys.argv[1] if len(sys.argv) > 1 else os.path.join(tempfile.gettempdir(), "bahr_sim_surveys")
PORT = sys.argv[2] if len(sys.argv) > 2 else "5011"
sys.path.insert(0, PI_DIR)
import boat_control  # noqa: E402
import depth_reader  # noqa: E402
import gnss_reader  # noqa: E402
import imu_reader  # noqa: E402

LAT0, LON0 = 39.8320, 32.8330
R = 6371000.0
OFFSET = -180.0  # boat_control varsayilani: burun = anten + OFFSET
T0 = time.monotonic()


class Sim:
    def __init__(self):
        self.lock = threading.Lock()
        self.n = self.e = 0.0
        self.heading, self.rate, self.speed = 30.0, 0.0, 0.0
        self.thr = self.turn = 0.0
        self.t = time.monotonic()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            time.sleep(0.02)
            with self.lock:
                dt, self.t = time.monotonic() - self.t, time.monotonic()
                self.rate += (70.0 * self.turn - self.rate) / 0.7 * dt
                self.heading = (self.heading + self.rate * dt) % 360
                self.speed += (3.0 * self.thr - self.speed) / 1.5 * dt
                h = math.radians(self.heading)
                self.n += (self.speed * math.cos(h) + 0.05) * dt   # hafif akinti
                self.e += (self.speed * math.sin(h) + 0.03) * dt

    def latlon(self):
        return (LAT0 + math.degrees(self.n / R), LON0 + math.degrees(self.e / (R * math.cos(math.radians(LAT0)))))


SIM = Sim()


def us_to_cmd(us):  # notr 1485, span 485, iki kanal ters
    return -(us - 1485) / 485.0


class SimOut:
    mode = "dry-run"

    def __init__(self, neutral):
        pass

    def write(self, left_us, right_us):
        left, right = us_to_cmd(left_us), us_to_cmd(right_us)
        with SIM.lock:
            SIM.thr, SIM.turn = (left + right) / 2, (left - right) / 2

    def close(self):
        pass


class FakeGnss:
    written = 0
    write_errors = 0

    def __init__(self, *a, **k):
        self._t = -1.0
        self._z = None

    def write(self, data):
        self.written += len(data)

    def latest(self):
        t = time.monotonic() - T0
        if t - self._t >= 0.1:  # 10 Hz yon olcumu
            self._t, self._z = t, (SIM.heading - OFFSET) % 360
        lat, lon = SIM.latlon()
        return {"link": True, "errors": 0,
                "pos": {"sol": "SOL_COMPUTED", "type": "NARROW_INT", "lat": lat, "lon": lon, "hgt": 850.0,
                        "lat_std": 0.02, "lon_std": 0.02, "sats_tracked": 34, "sats_used": 29,
                        "gps_unix": round(time.time(), 2), "diff_age": 1.0, "age": 0.05},
                "hdg": {"sol": "SOL_COMPUTED", "type": "NARROW_INT", "heading": self._z, "pitch": 0.0,
                        "baseline": 0.7, "hdg_std": 0.4, "sats_used": 25, "age": round(t - self._t, 3)}}


class FakeImu:
    def __init__(self, *a, **k):
        pass

    def latest(self):
        return {"yaw": -SIM.heading, "pitch": 1.0 * math.sin(time.time()), "roll": 3.0 * math.sin(time.time() / 2),
                "ax": 0, "ay": 0, "az": 9.8, "gyaw": -SIM.heading, "gz": -SIM.rate, "age": 0.01, "errors": 0,
                "resets": 0}

    def stop(self):
        pass


class FakeDepth:
    def __init__(self, *a, **k):
        pass

    def latest(self):
        dn, de = SIM.n - 15, SIM.e - 20
        d = 2.0 + 6.0 * math.exp(-(dn * dn + de * de) / 300.0)
        return {"depth": round(d, 2), "depth_age": 0.1, "src": "DPT", "temp": 18.5, "link": True, "errors": 0}


if __name__ == "__main__":
    os.makedirs(SURVEY_DIR, exist_ok=True)
    gnss_reader.GnssReader = FakeGnss
    imu_reader.ImuReader = FakeImu
    depth_reader.DepthReader = FakeDepth
    boat_control.DryRun = SimOut
    boat_control.SURVEY_DIR = SURVEY_DIR
    sys.argv = ["boat_control.py", "--port", PORT, "--limit", "1.0", "--rtcm-port", "0"]
    boat_control.main()
