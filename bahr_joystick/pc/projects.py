"""Calismalar (projeler): bir alanin plani + o alanda yapilan olcum seferleri.

projects/<klasor>/project.json   ad, olusturma, plan (alan/engeller/ayarlar/hatlar), seferler listesi
projects/<klasor>/runs/<gorev-id>.csv   her olcum seferi (Pi'den gelen olcumler, arayuzun yazdigi CSV)

2026-12-06: "gorev 1 diye kayit aldim, o calismaya girip baska bir zaman tekrar olcum yapabilmek istiyorum".
Her sefer ayri saklanir; eski surveys/ CSV'leri bir calismaya sefer olarak eklenebilir (kopyalanir, silinmez).
"""
import csv
import json
import os
import re
import shutil
import time

PROJECTS_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "projects"))
OLD_SURVEYS_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "surveys"))
FILE = "project.json"

_TR = str.maketrans("çğıöşüÇĞİÖŞÜ", "cgiosuCGIOSU")


def slugify(name):
    s = re.sub(r"[^A-Za-z0-9]+", "-", name.translate(_TR)).strip("-").lower()
    return s[:40] or "calisma"


def _now():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def _write(path, data):
    """Atomik yaz: yarim kalan dosya calismayi bozmasin."""
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def csv_count(path):
    """CSV'deki olcum sayisi (baslik haric); dosya yoksa 0."""
    try:
        with open(path, encoding="utf-8") as f:
            return max(0, sum(1 for line in f if line.strip()) - 1)
    except OSError:
        return 0


class Project:
    def __init__(self, folder):
        self.dir = folder
        self.path = os.path.join(folder, FILE)
        with open(self.path, encoding="utf-8") as f:
            self.data = json.load(f)
        if not self.data.get("bahr_project"):
            raise ValueError("çalışma dosyası değil")
        self.data.setdefault("runs", [])

    # --- olusturma / liste ---
    @classmethod
    def create(cls, name, root=PROJECTS_DIR):
        name = name.strip()
        if not name:
            raise ValueError("çalışma adı boş")
        os.makedirs(root, exist_ok=True)
        base, k = slugify(name), 1
        folder = os.path.join(root, base)
        while os.path.exists(folder):
            k += 1
            folder = os.path.join(root, f"{base}-{k}")
        os.makedirs(os.path.join(folder, "runs"))
        _write(os.path.join(folder, FILE), {"bahr_project": 1, "name": name, "created": _now(), "updated": _now(),
                                            "plan": None, "runs": []})
        return cls(folder)

    @staticmethod
    def list(root=PROJECTS_DIR):
        """-> [Project], son guncellenen once. Bozuk klasorler atlanir."""
        out = []
        if not os.path.isdir(root):
            return out
        for d in os.listdir(root):
            try:
                out.append(Project(os.path.join(root, d)))
            except (OSError, ValueError, KeyError):
                continue
        return sorted(out, key=lambda p: p.data.get("updated", ""), reverse=True)

    # --- ozellikler ---
    @property
    def name(self):
        return self.data.get("name", os.path.basename(self.dir))

    @property
    def runs_dir(self):
        return os.path.join(self.dir, "runs")

    @property
    def plan(self):
        return self.data.get("plan")

    def runs(self):
        """-> [{"id","started","csv"(tam yol),"count","imported"}], eskiden yeniye."""
        out = []
        for r in self.data["runs"]:
            path = os.path.join(self.dir, r["csv"])
            out.append(dict(r, csv=path, count=csv_count(path)))
        return out

    def summary(self):
        runs = self.runs()
        p = self.plan or {}
        last = max((r["started"] for r in runs), default=None)
        return {"runs": len(runs), "points": sum(r["count"] for r in runs), "last_run": last,
                "lines": len(set(p.get("lanes") or [])) or len(p.get("lines") or []),
                "has_plan": bool(p.get("corners")), "area_m2": p.get("area_m2")}

    # --- kayit ---
    def save(self):
        self.data["updated"] = _now()
        _write(self.path, self.data)

    def set_plan(self, plan_data):
        if plan_data == self.data.get("plan"):
            return False
        self.data["plan"] = plan_data
        self.save()
        return True

    def add_run(self, run_id, imported=False):
        """Yeni olcum seferi (Baslat ile yeni gorev). CSV'yi arayuzun olcum paneli runs/ altina yazar."""
        if any(r["id"] == run_id for r in self.data["runs"]):
            return
        self.data["runs"].append({"id": run_id, "started": _now(), "csv": f"runs/{run_id}.csv",
                                  "imported": imported})
        self.save()

    def import_csv(self, src):
        """Eski bir olcum CSV'sini sefer olarak ekle (kopyalar; kaynak yerinde kalir). -> sefer id."""
        rid = re.sub(r"[^A-Za-z0-9_-]", "", os.path.splitext(os.path.basename(src))[0])[:60] or "eski"
        base, k = rid, 1
        while any(r["id"] == rid for r in self.data["runs"]):
            k += 1
            rid = f"{base}-{k}"
        os.makedirs(self.runs_dir, exist_ok=True)
        shutil.copyfile(src, os.path.join(self.runs_dir, f"{rid}.csv"))
        started = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(src)))
        m = re.search(r"(\d{8})-(\d{6})", rid)  # gorev-YYYYMMDD-HHMMSS: gercek baslama zamani
        if m:
            d, t = m.groups()
            started = f"{d[:4]}-{d[4:6]}-{d[6:]} {t[:2]}:{t[2:4]}:{t[4:]}"
        self.data["runs"].append({"id": rid, "started": started, "csv": f"runs/{rid}.csv", "imported": True})
        self.data["runs"].sort(key=lambda r: r["started"])
        self.save()
        return rid


def read_points(path):
    """Sefer CSV'si -> haritaya cizilecek noktalar [{"lat","lon","depth_m","depth_corr_m","line"}].
    Hem arayuzun CSV'sini (n,gnss_unix,lat,lon,...) hem Pi'nin CSV'sini okur (baslik adlarina bakar)."""
    out = []
    try:
        with open(path, encoding="utf-8", newline="") as f:
            for row in csv.DictReader(f):
                try:
                    p = {"lat": float(row["lat"]), "lon": float(row["lon"])}
                except (KeyError, TypeError, ValueError):
                    continue
                for key in ("depth_m", "depth_corr_m"):
                    try:
                        p[key] = float(row[key]) if row.get(key) not in (None, "", "None") else None
                    except ValueError:
                        p[key] = None
                p["line"] = row.get("line")
                out.append(p)
    except OSError:
        pass
    return out
