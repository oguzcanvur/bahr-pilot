"""BNO086 IMU okuyucu, ayri bir surecte calisir.

I2C hatti kilitlenirse (BNO08x'te Pi'de oluyor) okuma takilabilir; ayri surec
oldugu icin motor kontrol dongusu bundan etkilenmez. Son degerler paylasilan
bellekte durur, latest() ile alinir.
"""
import math
import multiprocessing as mp
import signal
import time

# yaw: pusulali (manyetik kuzey, motorlardan etkilenebilir) · gyaw: pusulasiz (game rotation
# vector, parazitsiz ama yavas kayar; yon tutma bunu kullanir) · gz: dikey eksende donus hizi, deg/s
FIELDS = ("yaw", "pitch", "roll", "ax", "ay", "az", "gyaw", "gz", "t", "errors", "resets")
_T, _ERR, _RES = FIELDS.index("t"), FIELDS.index("errors"), FIELDS.index("resets")
READ_HZ = 50


def euler_deg(i, j, k, real):
    """Kuaterniyon -> (yaw, pitch, roll), derece."""
    roll = math.atan2(2 * (real * i + j * k), 1 - 2 * (i * i + j * j))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (real * j - k * i))))
    yaw = math.atan2(2 * (real * k + i * j), 1 - 2 * (j * j + k * k))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def _open(address, bus):
    from adafruit_bno08x import (BNO_REPORT_ACCELEROMETER, BNO_REPORT_GAME_ROTATION_VECTOR,
                                 BNO_REPORT_GYROSCOPE, BNO_REPORT_ROTATION_VECTOR)
    from adafruit_bno08x.i2c import BNO08X_I2C
    from adafruit_extended_bus import ExtendedI2C

    bno = BNO08X_I2C(ExtendedI2C(bus), address=address)
    for report in (BNO_REPORT_ROTATION_VECTOR, BNO_REPORT_ACCELEROMETER, BNO_REPORT_GAME_ROTATION_VECTOR,
                   BNO_REPORT_GYROSCOPE):
        for _ in range(8):  # rapor acarken paketler ara ara bozuk geliyor
            try:
                bno.enable_feature(report)
                break
            except RuntimeError:
                time.sleep(0.2)
        else:
            raise RuntimeError(f"rapor 0x{report:02X} acilamadi")
    return bno


def _run(shared, address, bus):
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C'yi ana surec yonetir
    errors = resets = 0
    while True:
        try:
            bno = _open(address, bus)
        except Exception as e:  # kutuphane farkli hata tipleri atabiliyor
            errors += 1
            shared[_ERR] = errors
            print(f"[imu] acilamadi: {type(e).__name__}: {e}", flush=True)
            time.sleep(2.0)
            continue
        print("[imu] hazir", flush=True)
        streak = 0
        while streak < 10:  # ust uste 10 hata -> yeniden ac
            try:
                yaw, pitch, roll = euler_deg(*bno.quaternion)
                ax, ay, az = bno.acceleration
                gyaw = euler_deg(*bno.game_quaternion)[0]
                gz = math.degrees(bno.gyro[2])
                with shared.get_lock():
                    shared[:_T + 1] = [yaw, pitch, roll, ax, ay, az, gyaw, gz, time.monotonic()]
                streak = 0
            except Exception:
                errors += 1
                streak += 1
                shared[_ERR] = errors
                time.sleep(0.1)
            time.sleep(1.0 / READ_HZ)
        resets += 1
        shared[_RES] = resets
        print(f"[imu] cok hata, yeniden aciliyor ({resets}. kez)", flush=True)
        time.sleep(1.0)


class ImuReader:
    def __init__(self, address=0x4B, bus=3):
        """bus=3: config.txt'deki i2c-gpio (yazilimsal I2C); Pi'nin donanim I2C'si
        BNO08x'in clock stretching'ini kaldiramayip hatti kilitliyordu."""
        self.shared = mp.Array("d", len(FIELDS))
        self.shared[_T] = -1e9
        self.proc = mp.Process(target=_run, args=(self.shared, address, bus), daemon=True)
        self.proc.start()

    def latest(self):
        with self.shared.get_lock():
            vals = list(self.shared)
        d = dict(zip(FIELDS, vals))
        d["age"] = time.monotonic() - d.pop("t")
        d["errors"], d["resets"] = int(d["errors"]), int(d["resets"])
        return d

    def stop(self):
        self.proc.terminate()
        self.proc.join(1.0)
