"""BNO086 IMU okuma testi (Pi tarafi).

Yon (yaw), yalpa (roll), baş-kic (pitch), ivme ve donus hizini belirli bir sure
boyunca basar; sonunda okuma sayisini ve hata sayisini ozetler.

  ~/bahr-boat/.venv/bin/python imu_test.py --seconds 20
  ~/bahr-boat/.venv/bin/python imu_test.py --game      # pusulasiz (sadece jiroskop)
"""
import argparse
import math
import time

from adafruit_extended_bus import ExtendedI2C
from adafruit_bno08x import (
    BNO_REPORT_ACCELEROMETER,
    BNO_REPORT_GAME_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_ROTATION_VECTOR,
)
from adafruit_bno08x.i2c import BNO08X_I2C


def euler_deg(i, j, k, real):
    """Kuaterniyon -> (yaw, pitch, roll), derece."""
    roll = math.atan2(2 * (real * i + j * k), 1 - 2 * (i * i + j * j))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (real * j - k * i))))
    yaw = math.atan2(2 * (real * k + i * j), 1 - 2 * (j * j + k * k))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--address", type=lambda s: int(s, 0), default=0x4B)
    ap.add_argument("--bus", type=int, default=3, help="3 = i2c-gpio (yazilimsal), 1 = donanim I2C")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--hz", type=float, default=5.0, help="ekrana basma hizi")
    ap.add_argument("--game", action="store_true", help="pusulasiz game rotation vector kullan")
    args = ap.parse_args()

    bno = BNO08X_I2C(ExtendedI2C(args.bus), address=args.address)
    rot_report = BNO_REPORT_GAME_ROTATION_VECTOR if args.game else BNO_REPORT_ROTATION_VECTOR
    for report in (rot_report, BNO_REPORT_ACCELEROMETER, BNO_REPORT_GYROSCOPE):
        for attempt in range(1, 6):  # Pi I2C'de BNO08x paketleri ara ara bozuk geliyor
            try:
                bno.enable_feature(report)
                break
            except RuntimeError as e:
                print(f"enable_feature(0x{report:02X}) deneme {attempt}: {e}", flush=True)
                time.sleep(0.2)
        else:
            raise SystemExit(f"rapor 0x{report:02X} acilamadi")
    print(f"BNO08x 0x{args.address:02X} hazir, kaynak={'game (pusulasiz)' if args.game else 'rotation (pusulali)'}",
          flush=True)
    print(f"{'saat':8s} {'yaw':>7s} {'pitch':>7s} {'roll':>7s} | {'ax':>6s} {'ay':>6s} {'az':>6s} | "
          f"{'gx':>6s} {'gy':>6s} {'gz':>6s}", flush=True)

    reads = errors = 0
    end = time.monotonic() + args.seconds
    next_print = 0.0
    while time.monotonic() < end:
        try:
            quat = bno.game_quaternion if args.game else bno.quaternion
            accel = bno.acceleration
            gyro = bno.gyro
            reads += 1
        except Exception as e:  # kutuphane I2C/paket hatalarinda farkli tipler atabiliyor
            errors += 1
            print(f"{time.strftime('%T')} HATA: {type(e).__name__}: {e}", flush=True)
            time.sleep(0.1)
            continue
        now = time.monotonic()
        if now >= next_print:
            next_print = now + 1.0 / args.hz
            yaw, pitch, roll = euler_deg(*quat)
            print(f"{time.strftime('%T')} {yaw:7.1f} {pitch:7.1f} {roll:7.1f} | "
                  f"{accel[0]:6.2f} {accel[1]:6.2f} {accel[2]:6.2f} | "
                  f"{math.degrees(gyro[0]):6.1f} {math.degrees(gyro[1]):6.1f} {math.degrees(gyro[2]):6.1f}",
                  flush=True)
    print(f"ozet: {reads} okuma, {errors} hata, {reads / args.seconds:.0f} okuma/s", flush=True)


if __name__ == "__main__":
    main()
