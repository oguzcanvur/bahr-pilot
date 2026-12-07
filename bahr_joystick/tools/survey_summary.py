"""Saha tarama CSV'lerini analiz et: fix, hiz, burun yonu vs gercek gidis yonu (COG), hat duzlugu."""
import csv
import glob
import math
import statistics as S
import sys

R = 6371000.0


def xy(o, p):
    k = math.cos(math.radians(o[0]))
    return (math.radians(p[1] - o[1]) * R * k, math.radians(p[0] - o[0]) * R)


def wrap(a):
    return (a + 180) % 360 - 180


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))] if v else float("nan")


for path in sorted(glob.glob(sys.argv[1])):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    print(f"\n===== {path.split(chr(92))[-1]}  ({len(rows)} olcum)")
    t = [float(r["gnss_unix"]) for r in rows]
    print(f"sure {t[-1] - t[0]:.0f} s  | fix: { {f: sum(1 for r in rows if r['fix'] == f) for f in set(r['fix'] for r in rows)} }"
          f"  | uydu {min(int(r['sats']) for r in rows)}-{max(int(r['sats']) for r in rows)}")
    o = (float(rows[0]["lat"]), float(rows[0]["lon"]))
    P = [xy(o, (float(r["lat"]), float(r["lon"]))) for r in rows]
    H = [float(r["heading"]) if r["heading"] else None for r in rows]
    diffs, speeds, hjump, gaps = [], [], [], []
    for i in range(1, len(rows)):
        dx, dy = P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]
        d, dt = math.hypot(dx, dy), t[i] - t[i - 1]
        if dt <= 0:
            continue
        gaps.append(dt)
        speeds.append(d / dt)
        cog = math.degrees(math.atan2(dx, dy)) % 360
        if H[i] is not None and H[i - 1] is not None:
            hjump.append(abs(wrap(H[i] - H[i - 1])) / dt)
            if rows[i]["line"] == rows[i - 1]["line"] and d > 0.6:
                hm = (H[i - 1] + wrap(H[i] - H[i - 1]) / 2) % 360
                diffs.append(wrap(hm - cog))
    print(f"hiz m/s: medyan {S.median(speeds):.2f}  p90 {pct(speeds, .9):.2f}  max {max(speeds):.2f}"
          f"  | ornek araligi s: medyan {S.median(gaps):.1f} max {max(gaps):.1f}")
    print(f"burun - gidis yonu (COG) farki: medyan {S.median(diffs):+.0f}°  "
          f"|fark| medyan {S.median([abs(x) for x in diffs]):.0f}°  p90 {pct([abs(x) for x in diffs], .9):.0f}°  "
          f">60°: %{100 * sum(abs(x) > 60 for x in diffs) / len(diffs):.0f}")
    print(f"burun degisimi °/s (ardisik olcumler): medyan {S.median(hjump):.1f}  p90 {pct(hjump, .9):.1f}"
          f"  max {max(hjump):.0f}")
    # hat basina: PCA ile hat yonu, hattan sapma (duzluk)
    lines = sorted(set(int(r["line"]) for r in rows))
    for ln in lines:
        idx = [i for i, r in enumerate(rows) if int(r["line"]) == ln]
        if len(idx) < 5:
            print(f"  hat {ln}: {len(idx)} olcum (az)")
            continue
        pts = [P[i] for i in idx]
        mx, my = S.mean(p[0] for p in pts), S.mean(p[1] for p in pts)
        sxx = sum((p[0] - mx) ** 2 for p in pts)
        syy = sum((p[1] - my) ** 2 for p in pts)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
        ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
        ux, uy = math.cos(ang), math.sin(ang)
        off = [abs(-(p[0] - mx) * uy + (p[1] - my) * ux) for p in pts]
        along = [(p[0] - mx) * ux + (p[1] - my) * uy for p in pts]
        brg = (90 - math.degrees(ang)) % 360
        hd = [H[i] for i in idx if H[i] is not None]
        print(f"  hat {ln}: {len(idx):3d} olcum  uzunluk {max(along) - min(along):5.1f} m  yon {brg:5.1f}°/"
              f"{(brg + 180) % 360:5.1f}°  hattan sapma medyan {S.median(off):.2f} m  max {max(off):.2f} m"
              f"  derinlik {min(float(rows[i]['depth_m']) for i in idx):.2f}-{max(float(rows[i]['depth_m']) for i in idx):.2f}")
