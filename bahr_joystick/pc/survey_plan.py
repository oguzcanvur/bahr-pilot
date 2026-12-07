"""Batimetri gorevi planlayici: kose noktalarindan (poligon) paralel hatlar (cim bicme deseni).

Donanimdan bagimsiz; tests/test_survey_plan.py ile test edilir. Hesap, alanin agirlik
merkezine gore yerel duzlemde (metre) yapilir; birkac km'lik alanlar icin yeterli.
"""
import math

EARTH_R = 6371000.0


def _to_local(points, origin):
    lat0, lon0 = origin
    k = math.cos(math.radians(lat0))
    return [(math.radians(lon - lon0) * EARTH_R * k, math.radians(lat - lat0) * EARTH_R) for lat, lon in points]


def _to_latlon(xy, origin):
    lat0, lon0 = origin
    k = math.cos(math.radians(lat0))
    return [(lat0 + math.degrees(y / EARTH_R), lon0 + math.degrees(x / (EARTH_R * k))) for x, y in xy]


def _rotate(pts, ang):
    c, s = math.cos(ang), math.sin(ang)
    return [(x * c - y * s, x * s + y * c) for x, y in pts]


def polygon_area_m2(polygon):
    origin = (sum(p[0] for p in polygon) / len(polygon), sum(p[1] for p in polygon) / len(polygon))
    xy = _to_local(polygon, origin)
    return abs(sum(xy[i][0] * xy[i - 1][1] - xy[i - 1][0] * xy[i][1] for i in range(len(xy)))) / 2


def longest_edge_bearing(polygon):
    """En uzun kenarin yonu (kuzeyden saat yonu, 0..180)."""
    origin = polygon[0]
    xy = _to_local(polygon, origin)
    best, ang = -1.0, 0.0
    for i in range(len(xy)):
        (x1, y1), (x2, y2) = xy[i - 1], xy[i]
        d = math.hypot(x2 - x1, y2 - y1)
        if d > best:
            best, ang = d, math.degrees(math.atan2(x2 - x1, y2 - y1)) % 180.0
    return ang


#  --- engel bolgeleri (samandira, fiskiye...) ---
# Engel: (lat, lon, r_m, pay_m). r = kullanicinin sectigi yaricap (Pi bu halkaya girilirse durur);
# pay = isaretlendigi andaki GNSS fix'ine gore konum belirsizligi. Plan r + pay + CLEARANCE_M'ye girmez.
CLEARANCE_M = 0.3  # yolun, pay halkasinin da disinda kalmasi (hat takip hatasi icin)
_FIX_MARGIN = (("NARROW_INT", 0.5), ("L1_INT", 0.5), ("WIDE_INT", 0.5), ("NARROW_FLOAT", 1.0), ("L1_FLOAT", 1.0),
               ("IONOFREE_FLOAT", 1.0))
_NGON = 12          # dolanma yolu: daireyi disaridan saran 12-gen


def gnss_margin(fix_type):
    """Isaretleme anindaki fix'e gore GNSS payi (m): RTK FIX 0.5, FLOAT 1, digerleri (SINGLE...) 2."""
    return dict(_FIX_MARGIN).get(fix_type or "", 2.0)


def zone_radius(ob):
    """Planin girmeyecegi yaricap: r + pay."""
    return ob[2] + ob[3]


def _seg_point_dist(c, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((c[0] - ax) * dx + (c[1] - ay) * dy) / L2))
    return math.hypot(ax + t * dx - c[0], ay + t * dy - c[1])


def _blocked(a, b, circles, tol=1e-6):
    """a-b dogrusu hangi dairelerin (cx, cy, R) icinden geciyor -> indeksler."""
    return [i for i, (cx, cy, r) in enumerate(circles) if _seg_point_dist((cx, cy), a, b) < r - tol]


def avoid_path_xy(a, b, circles, clearance=CLEARANCE_M):
    """a'dan b'ye dairelere girmeyen en kisa yol (yerel metre) -> [a, ..., b].
    Gorunurluk grafigi: ilgili her daire, yaricapi (R+clearance) olan daireyi disaridan saran 12-gene cevrilir;
    a, b ve bu kosegenler arasinda hicbir daireye girmeyen kenarlarla Dijkstra. Once yalnizca a-b'yi kesen
    daireler alinir; bulunan yol baska daireye girerse o da eklenip yeniden aranir."""
    if not _blocked(a, b, circles):
        return [a, b]
    used = set(_blocked(a, b, circles))
    for _ in range(12):
        nodes = [a, b]
        rr = 1.0 / math.cos(math.pi / _NGON)
        for i in sorted(used):
            cx, cy, r = circles[i]
            R = (r + clearance) * rr
            nodes += [(cx + R * math.cos(2 * math.pi * k / _NGON), cy + R * math.sin(2 * math.pi * k / _NGON))
                      for k in range(_NGON)]
        sub = [circles[i] for i in sorted(used)]
        n = len(nodes)
        dist, prev, done = [math.inf] * n, [None] * n, [False] * n
        dist[0] = 0.0
        for _ in range(n):  # Dijkstra (dugum sayisi kucuk)
            u = min((i for i in range(n) if not done[i]), key=lambda i: dist[i], default=None)
            if u is None or dist[u] == math.inf or u == 1:
                break
            done[u] = True
            for v in range(n):
                if done[v] or v == u:
                    continue
                d = dist[u] + math.dist(nodes[u], nodes[v])
                if d < dist[v] and not _blocked(nodes[u], nodes[v], sub, tol=1e-3):
                    dist[v], prev[v] = d, u
        if dist[1] == math.inf:
            return None  # yol yok (or. nokta bir dairenin icinde)
        path, k = [], 1
        while k is not None:
            path.append(nodes[k])
            k = prev[k]
        path.reverse()
        hit = set()
        for p, q in zip(path, path[1:]):
            hit.update(_blocked(p, q, circles, tol=1e-3))
        if hit <= used:
            return path
        used |= hit
    return None


# --- hat sonu U donusu (bahr-gcs gcs/mission_planner.py SurveyPlanner._turn_points / _canonical_turn) ---
_ARC_STEP_DEG = 20.0   # yay noktalari en fazla bu acida bir
MIN_CHORD_M = 2.0      # noktalar bundan yakin olmasin: Pi parcanin sonuna 1 m kala sonrakine gecer


def _arc_pts(centre, radius, start_deg, end_deg, clockwise):
    """Yay uzerindeki ara noktalar (iki uc haric)."""
    sweep = (end_deg - start_deg) % 360.0
    if clockwise:
        sweep = -((start_deg - end_deg) % 360.0)
    # bahr-gcs'te de olan gizli hata: bas ve son aci yuvarlama farkiyla esitse modulo 359.99° verip tam halka
    # ciziyordu (hat araligi = donus capi oldugunda). Neredeyse 0 ya da 360 = yay yok.
    if abs(sweep) < 1e-6 or abs(abs(sweep) - 360.0) < 1e-6:
        return []
    steps = max(1, int(math.ceil(abs(sweep) / _ARC_STEP_DEG)))
    steps = min(steps, max(1, int(abs(math.radians(sweep)) * radius // MIN_CHORD_M)))
    return [(centre[0] + radius * math.cos(math.radians(start_deg + sweep * k / steps)),
             centre[1] + radius * math.sin(math.radians(start_deg + sweep * k / steps))) for k in range(1, steps)]


def _canonical_turn(offset, radius):
    """(0,0)'dan +u yonunde cikip (0,offset)'e -u yonunde giren U donusu, +u tarafina tasar. Uclar haric."""
    def ang(c, p):
        return math.degrees(math.atan2(p[1] - c[1], p[0] - c[0]))
    if offset >= 2.0 * radius - 1e-6:  # hatlar donus capindan genis (ya da esit): yarim daire
        return _arc_pts((0.0, offset / 2.0), offset / 2.0, -90.0, 90.0, clockwise=False)
    # hatlar dar: once disa kivril, genis yay, geri don (uc yay)
    c1, c3 = (0.0, radius), (0.0, offset - radius)
    half = radius - offset / 2.0
    c2 = (math.sqrt(max(0.0, 4.0 * radius * radius - half * half)), offset / 2.0)
    t1 = ((c1[0] + c2[0]) / 2.0, (c1[1] + c2[1]) / 2.0)
    t2 = ((c2[0] + c3[0]) / 2.0, (c2[1] + c3[1]) / 2.0)
    pts = _arc_pts(c1, radius, -90.0, ang(c1, t1), clockwise=False) + [t1]
    pts += _arc_pts(c2, radius, ang(c2, t1), ang(c2, t2), clockwise=True) + [t2]
    pts += _arc_pts(c3, radius, ang(c3, t2), 90.0, clockwise=False)
    return pts


def u_turn_xy(prev_lane, entry, radius):
    """Onceki hattin sonundan (prev_lane[1]) sonraki hattin basina (entry) U donusu ara noktalari (yerel m) ya da
    None (hatlar ters yonlu degil / yan kayma yok: U donusu gerekmez)."""
    (ax, ay), (bx, by) = prev_lane
    L = math.hypot(bx - ax, by - ay)
    if L < 1e-6 or radius <= 0:
        return None
    ux, uy = (bx - ax) / L, (by - ay) / L
    nx, ny = -uy, ux
    ex, ey = entry[0] - bx, entry[1] - by
    fwd, off = ex * ux + ey * uy, ex * nx + ey * ny   # giris noktasi: hat yonunde ne kadar ileri, yanda ne kadar
    if abs(off) < 0.5:
        return None
    turn_x = max(0.0, fwd)  # iki ucu da disaridaki ortak donus cizgisine cek (yay alana geri kesmesin)
    sign = 1.0 if off > 0 else -1.0
    local = []
    if turn_x > 1e-6:
        local.append((turn_x, 0.0))
    local += [(turn_x + u, sign * v) for u, v in _canonical_turn(abs(off), radius)]
    if turn_x - fwd > 1e-6:
        local.append((turn_x, off))
    return [(bx + x * ux + y * nx, by + x * uy + y * ny) for x, y in local]


def turn_overshoot_m(spacing_m, radius):
    """Donus, hat aralığının yarisindan buyuk yaricapla alanin ne kadar disina tasar (bahr-gcs uyarisi)."""
    if radius <= spacing_m / 2.0:
        return 0.0
    return math.sqrt(max(0.0, 4 * radius ** 2 - (radius - spacing_m / 2.0) ** 2)) + radius


def build_segments(lines, lanes, obstacles, turn_radius=0.0, kinds=None):
    """Olcum hatlarini (sirayla) yol parcalariyla birlestir.
    -> [((lat,lon),(lat,lon), olcum_mu, hat_no), ...]. Iki hat arasi:
      - farkli hatlar ters yonluyse ve turn_radius > 0: U donusu yayi (olcum yok, tur "turn"),
      - duz gecis / donus bir engel bolgesine giriyorsa: bolgeyi dolanan yol (tur "detour"),
      - yoksa parca eklenmez (Pi bir sonraki parcanin basina duz gider).
    kinds verilirse her parcanin turu ("line" / "turn" / "detour") ona eklenir."""
    if not lines:
        return []
    pts = [p for ln in lines for p in ln] + [(o[0], o[1]) for o in obstacles]
    origin = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
    circles = [(*_to_local([(o[0], o[1])], origin)[0], zone_radius(o)) for o in obstacles]
    segs, kinds = [], kinds if kinds is not None else []
    for i, (p, q) in enumerate(lines):
        if i > 0:
            prev = _to_local(list(lines[i - 1]), origin)
            a, b = prev[1], _to_local([p], origin)[0]
            path, kind = [a, b], "detour"
            if turn_radius > 0 and lanes[i] != lanes[i - 1]:
                arc = u_turn_xy(prev, b, turn_radius)
                if arc:
                    cand = [a] + arc + [b]
                    blocked = any(_blocked(cand[k], cand[k + 1], circles) for k in range(len(cand) - 1))
                    if not blocked:
                        path, kind = cand, "turn"
            if kind == "detour" and circles:
                found = avoid_path_xy(a, b, circles)
                path = found if found is not None else [a, b]
            if len(path) > 2:
                ll = _to_latlon(path, origin)
                segs += [(ll[k], ll[k + 1], False, lanes[i]) for k in range(len(ll) - 1)]
                kinds += [kind] * (len(ll) - 1)
        segs.append((p, q, True, lanes[i]))
        kinds.append("line")
    return segs


def segments_length(segs, start_pt=None):
    """Parca listesinin toplam yolu (parcalar arasi duz gecisler dahil)."""
    total, prev = 0.0, start_pt
    for a, b, *_ in segs:
        if prev is not None:
            total += _dist_m(prev, a)
        total += _dist_m(a, b)
        prev = b
    return total


def plan_survey(polygon, spacing_m, bearing_deg=None, margin_m=None, obstacles=None, turn_radius=0.0,
                sample_m=1.0):
    """polygon: [(lat, lon), ...] (en az 3 kose, sirasi onemli degil degil: kenarlar sirayla).
    spacing_m: hatlar arasi mesafe. bearing_deg: hat yonu (None = en uzun kenara paralel).
    margin_m: kenardan iceri pay (None = spacing/2).
    -> {"lines": [[(lat,lon),(lat,lon)], ...] sirali ve yon degistirerek, "waypoints": [...],
        "length_m", "line_count", "bearing", "area_m2"}"""
    if len(polygon) < 3:
        raise ValueError("en az 3 köşe gerekli")
    if spacing_m <= 0:
        raise ValueError("hat aralığı 0'dan büyük olmalı")
    bearing = longest_edge_bearing(polygon) if bearing_deg is None else bearing_deg % 180.0
    margin = spacing_m / 2 if margin_m is None else margin_m
    origin = (sum(p[0] for p in polygon) / len(polygon), sum(p[1] for p in polygon) / len(polygon))
    # hatlar yerel x eksenine paralel olsun: dogu=x, kuzey=y; hat yonu bearing (kuzeyden) -> x ekseni
    ang = math.radians(bearing - 90.0)
    poly = _rotate(_to_local(polygon, origin), ang)
    obstacles = list(obstacles or [])
    # engeller ayni dondurulmus duzlemde; hatlar bolge + aciklik yaricapinda kesilir (dolanma yolu oradan baslar)
    obs_xy = [(*_rotate(_to_local([(o[0], o[1])], origin), ang)[0], zone_radius(o) + CLEARANCE_M) for o in obstacles]
    ys = [y for _, y in poly]
    rows = []  # her tarama satiri: o satirdaki hat parcalari (icbukey alanda birden cok)
    y = min(ys) + margin
    while y <= max(ys) - margin + 1e-9:
        xs = []
        for i in range(len(poly)):
            (x1, y1), (x2, y2) = poly[i - 1], poly[i]
            if (y1 <= y < y2) or (y2 <= y < y1):
                xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
        xs.sort()
        row = [((a + margin, y), (b - margin, y)) for a, b in zip(xs[0::2], xs[1::2]) if b - a > 2 * margin]
        for cx, cy, R in obs_xy:  # engel bolgesine denk gelen parcalari bol
            dy = abs(cy - y)
            if dy >= R:
                continue
            hw = math.sqrt(R * R - dy * dy)
            lo, hi = cx - hw, cx + hw
            cut = []
            for (ax, _), (bx, _) in row:
                if bx <= lo or ax >= hi:
                    cut.append(((ax, y), (bx, y)))
                    continue
                if lo - ax >= 1.0:
                    cut.append(((ax, y), (lo, y)))
                if bx - hi >= 1.0:
                    cut.append(((hi, y), (bx, y)))
            row = cut
        if row:
            rows.append((len(rows) + 1, row))
        y += spacing_m
    # cim bicme (bahr-gcs SurveyPlanner._sweep_lanes ile ayni mantik): satirlar sirayla, her satir bir
    # oncekinin ters ucundan girilir; parca, imlece yakin ucundan baslatilir. Boylece icbukey alanda bir
    # satirin parcalari arasinda alanin karsi ucuna gidip gelinmez.
    ordered, lanes, cursor = [], [], None
    for i, (lane_no, row) in enumerate(rows):
        for p, q in (row if i % 2 == 0 else list(reversed(row))):
            if cursor is not None and math.dist(cursor, q) < math.dist(cursor, p):
                p, q = q, p
            elif cursor is None and i % 2 == 1:
                p, q = q, p
            ordered.append((p, q))
            lanes.append(lane_no)
            cursor = q
    back = -ang
    lines = [_to_latlon(_rotate([p, q], back), origin) for p, q in ordered]
    plan = finish_plan(lines, lanes, obstacles, bearing, polygon_area_m2(polygon), turn_radius, sample_m)
    plan["turn_overshoot_m"] = turn_overshoot_m(spacing_m, turn_radius) if turn_radius > 0 else 0.0
    return plan


def finish_plan(lines, lanes, obstacles, bearing, area_m2, turn_radius=0.0, sample_m=1.0):
    """Hat parcalarindan tam plan: U donusleri, engel dolanmalari (segments + kinds), numarali rota noktalari,
    adim adim gorev listesi (steps), planlanan olcum noktalari. Elle hat ucu tasininca da cagrilir."""
    stats = path_stats(lines)
    kinds = []
    segs = build_segments(lines, lanes, obstacles or [], turn_radius, kinds)
    route = route_points(segs)
    return {"lines": lines, "lanes": lanes, "segments": segs, "kinds": kinds, "obstacles": list(obstacles or []),
            "turn_radius": turn_radius, "sample_m": sample_m,
            "waypoints": [pt for ln in lines for pt in ln], "length_m": segments_length(segs),
            "line_count": len(lines), "lane_count": max(lanes) if lanes else 0,
            "line_lengths": stats["line_lengths"], "transit_lengths": stats["transit_lengths"],
            "route": route, "steps": build_steps(segs, kinds, route, sample_m),
            "samples": sample_points(segs, sample_m), "bearing": bearing, "area_m2": area_m2}


def route_points(segs):
    """Haritada numaralanan rota noktalari: her olcum hattinin basi ve sonu, rota sirasiyla.
    -> [{"n": 1.., "pt": (lat,lon), "lane": hat, "what": "başı"/"sonu"}]"""
    out = []
    for a, b, rec, lane in segs:
        if rec:
            out.append({"n": len(out) + 1, "pt": a, "lane": lane, "what": "başı"})
            out.append({"n": len(out) + 1, "pt": b, "lane": lane, "what": "sonu"})
    return out


def sample_points(segs, sample_m, limit=4000):
    """Planlanan olcum noktalari: olcum hatlari uzerinde her sample_m'de bir (bahr-gcs _densify_lane)."""
    out = []
    if sample_m <= 0:
        return out
    for a, b, rec, lane in segs:
        if not rec:
            continue
        n = max(1, int(_dist_m(a, b) / sample_m + 1e-6))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, lane) for k in range(n + 1)]
        if len(out) >= limit:
            return out[:limit]
    return out


KIND_NAMES = {"turn": "Dönüş", "detour": "Engel dolanma", "transit": "Geçiş"}


def build_steps(segs, kinds, route, sample_m):
    """Gorevin adim adim listesi. Her adim: {"n", "kind" (start/line/turn/detour/transit), "lane", "text",
    "length_m", "pts" (haritada vurgulanacak yol), "seg": (ilk, son) parca indeksi (0'dan), "transit_of": parca
    indeksi ya da None (bu adim o parcanin basina giden duz gecis: Pi'de 'transit' iken)}."""
    steps = []
    if not segs:
        return steps
    rp = iter(route)
    rmap = {r["pt"]: r for r in route if r["what"] == "başı"}

    def add(kind, lane, text, pts, seg, transit_of=None):
        L = sum(_dist_m(pts[k], pts[k + 1]) for k in range(len(pts) - 1))
        steps.append({"n": len(steps) + 1, "kind": kind, "lane": lane, "text": text, "length_m": L, "pts": pts,
                      "seg": seg, "transit_of": transit_of})

    first = next((r for r in route), None)
    add("start", segs[0][3], f"Başlangıç: teknenin yerinden Nokta {first['n'] if first else 1}'e git", [segs[0][0]],
        (0, 0), transit_of=0)
    i, prev_end = 0, None
    while i < len(segs):
        a, b, rec, lane = segs[i]
        if prev_end is not None and _dist_m(prev_end, a) > 0.5:  # parcalar arasi duz gecis (Pi kendisi gider)
            add("transit", lane, "Geçiş: sonraki parçanın başına düz git", [prev_end, a], (i, i), transit_of=i)
        if rec:
            s, e = next(rp), next(rp)
            n = int(_dist_m(a, b) / sample_m + 1e-6) + 1 if sample_m > 0 else 0
            add("line", lane, f"Hat {lane}: Nokta {s['n']} → Nokta {e['n']} ölç (~{n} ölçüm)", [a, b], (i, i))
            prev_end = b
            i += 1
            continue
        j = i
        while j < len(segs) and not segs[j][2] and kinds[j] == kinds[i]:
            j += 1
        pts = [segs[i][0]] + [segs[k][1] for k in range(i, j)]
        nxt = rmap.get(segs[j][0]) if j < len(segs) else None  # bu dolanma/donus hangi noktaya varir
        what = KIND_NAMES.get(kinds[i], "Geçiş")
        tail = f" → Nokta {nxt['n']}" if nxt else ""
        extra = " (U dönüşü, ölçüm yok)" if kinds[i] == "turn" else " (ölçüm yok)"
        add(kinds[i], lane, f"{what}{tail}{extra}", pts, (i, j - 1))
        prev_end = segs[j - 1][1]
        i = j
    steps.append({"n": len(steps) + 1, "kind": "end", "lane": segs[-1][3], "text": "Görev biter (tekne durur)",
                  "length_m": 0.0, "pts": [segs[-1][1]], "seg": (len(segs), len(segs)), "transit_of": None})
    return steps


def step_index(steps, seg_idx1, pi_kind):
    """Pi'nin bildirdigi parca no (1..) ve tur (transit/line) -> o anki adimin indeksi (0'dan) ya da None."""
    if not steps:
        return None
    k = seg_idx1 - 1
    if pi_kind == "transit":
        for i, s in enumerate(steps):
            if s["transit_of"] == k:
                return i
    for i, s in enumerate(steps):
        if s["kind"] not in ("start", "transit", "end") and s["seg"][0] <= k <= s["seg"][1]:
            return i
    return None


def nearest_on_route(segs, pt):
    """Haritada tiklanan nokta -> rotadaki en yakin nokta: (parca 0.., parca basindan m, uzaklik m, (lat, lon)).
    Gorevi 'buradan devam' ile surdurmek icin (Pi: mission.jump). segs bos ise None."""
    if not segs:
        return None
    best = None
    for k, (a, b, *_) in enumerate(segs):
        (ax, ay), (bx, by), (cx, cy) = _to_local([a, b, pt], a)
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / L2))
        d = math.hypot(ax + t * dx - cx, ay + t * dy - cy)
        if best is None or d < best[2] + 1e-6:  # esitlikte sonraki parca: birlesim noktasi = sonrakinin basi
            best = (k, t * math.sqrt(L2), d, (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return best


def _dist_m(a, b):
    k = math.cos(math.radians((a[0] + b[0]) / 2))
    return math.hypot(math.radians(b[1] - a[1]) * EARTH_R * k, math.radians(b[0] - a[0]) * EARTH_R)


def path_stats(lines):
    """Hat listesinden uzunluklar (elle tasinmis hat uclarindan sonra da yeniden hesaplanir).
    -> {"line_lengths": [m], "transit_lengths": [hat i sonu -> hat i+1 basi, m], "length_m": toplam}"""
    line_lengths = [_dist_m(p, q) for p, q in lines]
    transit = [_dist_m(lines[i][1], lines[i + 1][0]) for i in range(len(lines) - 1)]
    return {"line_lengths": line_lengths, "transit_lengths": transit,
            "length_m": sum(line_lengths) + sum(transit)}


def sample_count(line_lengths, sample_m):
    """Hatlar uzerinde beklenen olcum sayisi (her sample_m'de bir, hat basi dahil)."""
    return sum(int(length / sample_m + 1e-6) + 1 for length in line_lengths) if sample_m > 0 else 0


def remaining_on_segments(segs, idx1, kind, along_m, seg_len_m):
    """Gorevde kalan yol, Pi'nin parca no'suna (1..N, olcum + dolanma parcalari) gore.
    kind: "transit" = parcanin basina gidiliyor, "line" = parcanin uzerinde."""
    if not segs:
        return 0.0
    i = max(0, min(len(segs) - 1, idx1 - 1))
    rest = max(0.0, seg_len_m - along_m)
    if kind == "transit":
        rest += _dist_m(segs[i][0], segs[i][1])
    for j in range(i + 1, len(segs)):
        rest += _dist_m(segs[j - 1][1], segs[j][0]) + _dist_m(segs[j][0], segs[j][1])
    return rest


def remaining_m(plan_lines, line_no, on_line, along_m, seg_len_m):
    """Gorevde kalan yol: su anki bolumun kalani + sonraki tum bolumler.
    line_no: Pi'nin bildirdigi hat (1..N); on_line: olcum hattinda mi (degilse o hatta gecis yolunda)."""
    st = path_stats(plan_lines)
    i = max(0, min(len(plan_lines) - 1, line_no - 1))
    rest = max(0.0, seg_len_m - along_m)
    if not on_line:
        rest += st["line_lengths"][i]  # gecisten sonra bu hattin tamami
    rest += sum(st["line_lengths"][i + 1:]) + sum(st["transit_lengths"][i:])
    return rest
