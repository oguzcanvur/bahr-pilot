"""Tuhaf anlari listele: uzun bosluk, hattan sapma, ani yon degisimi, burun/COG uyusmazligi."""
import csv
import glob
import math
import statistics as S
import sys
import time

R = 6371000.0


def xy(o, p):
    k = math.cos(math.radians(o[0]))
    return (math.radians(p[1] - o[1]) * R * k, math.radians(p[0] - o[0]) * R)


def wrap(a):
    return (a + 180) % 360 - 180


for path in sorted(glob.glob(sys.argv[1])):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    print(f"\n===== {path.split(chr(92))[-1]}")
    o = (float(rows[0]["lat"]), float(rows[0]["lon"]))
    P = [xy(o, (float(r["lat"]), float(r["lon"]))) for r in rows]
    t = [float(r["gnss_unix"]) for r in rows]
    # hat dogrusu (PCA) ve sapma
    fit = {}
    for ln in set(int(r["line"]) for r in rows):
        idx = [i for i, r in enumerate(rows) if int(r["line"]) == ln]
        pts = [P[i] for i in idx]
        mx, my = S.mean(p[0] for p in pts), S.mean(p[1] for p in pts)
        sxx = sum((p[0] - mx) ** 2 for p in pts)
        syy = sum((p[1] - my) ** 2 for p in pts)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
        a = 0.5 * math.atan2(2 * sxy, sxx - syy)
        fit[ln] = (mx, my, math.cos(a), math.sin(a))
    for i in range(1, len(rows)):
        r, q = rows[i], rows[i - 1]
        dt = t[i] - t[i - 1]
        dx, dy = P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]
        cog = math.degrees(math.atan2(dx, dy)) % 360
        h0, h1 = float(q["heading"]), float(r["heading"])
        mx, my, ux, uy = fit[int(r["line"])]
        off = -(P[i][0] - mx) * uy + (P[i][1] - my) * ux
        notes = []
        if dt > 5:
            notes.append(f"BOSLUK {dt:.0f}s (yer degisimi {math.hypot(dx, dy):.1f} m)")
        if abs(off) > 1.5:
            notes.append(f"hattan {off:+.1f} m")
        if dt > 0 and abs(wrap(h1 - h0)) / dt > 15:
            notes.append(f"yon {h0:.0f}->{h1:.0f} ({abs(wrap(h1 - h0)) / dt:.0f}°/s)")
        if r["line"] == q["line"] and math.hypot(dx, dy) > 0.6 and abs(wrap(h1 - cog)) > 30:
            notes.append(f"burun {h1:.0f} vs gidis {cog:.0f}")
        if r["line"] != q["line"]:
            notes.append(f"-- hat {q['line']} -> {r['line']}")
        if notes:
            ts = time.strftime("%H:%M:%S", time.localtime(t[i]))
            print(f"  {ts} n={r['n']:>3} hat {r['line']}: " + " | ".join(notes))
