"""Logo gorsellerinden (Gemini, 2026-12-07) arayuz varliklarini uret: pc/assets/
  icon.png     uygulama ikonu (yuvarlak kare, disi saydam), 512 px
  icon.ico     pencere / gorev cubugu ikonu (16-256 px)
  boat.png     yalniz turuncu katamaran (saydam): acilis animasyonu
  wordmark.png "BAHR" + kontur cizgileri (saydam, lacivert zemin ayrildi)
  gcs.png      alt yazi "GCS" (saydam)

Kullanim: python tools/make_logo_assets.py <ikon.jpg> <yazi.jpg>
"""
import os
import sys

from PIL import Image, ImageChops, ImageDraw, ImageFilter

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pc", "assets")


def unblend(im, bg):
    """Duz zemin rengini ayir: her pikseli (renk, alfa) yap, zemin = saydam. Parlama/kenar yumusakligi korunur."""
    im = im.convert("RGB")
    px = im.load()
    out = Image.new("RGBA", im.size)
    po = out.load()
    for y in range(im.height):
        for x in range(im.width):
            c = px[x, y]
            # yalniz zeminden parlak kisim: logoda zeminden koyu bir sey yok; koyu sapmalar JPEG / gradyan
            # gurultusu (eskiden "GCS"nin altinda koyu golge birakiyordu)
            a = max(max(0, c[i] - bg[i] - 4) / (255 - bg[i]) for i in range(3))
            a = min(1.0, a)
            if a < 0.03:
                po[x, y] = (0, 0, 0, 0)
                continue
            col = tuple(max(0, min(255, round((c[i] - bg[i] * (1 - a)) / a))) for i in range(3))
            po[x, y] = (*col, round(a * 255))
    return out


def bbox_of(im, bg, thr=40):
    diff = ImageChops.difference(im.convert("RGB"), Image.new("RGB", im.size, bg)).convert("L")
    return diff.point(lambda v: 255 if v > thr else 0).getbbox()


def main(icon_path, word_path):
    os.makedirs(OUT, exist_ok=True)
    navy = (14, 21, 31)

    # --- ikon: beyaz zeminden koyu yuvarlak kareyi kes ---
    src = Image.open(icon_path).convert("RGB")
    dark = src.convert("L").point(lambda v: 255 if v < 128 else 0)
    x0, y0, x1, y1 = dark.getbbox()
    sq = src.crop((x0, y0, x1, y1))
    side = max(sq.size)
    canvas = Image.new("RGB", (side, side), navy)
    canvas.paste(sq, ((side - sq.width) // 2, (side - sq.height) // 2))
    # yuvarlak kose maskesi: beyaz zemini kenarlardan doldurarak bul (icteki beyaz halkalar opak kalir)
    white = Image.new("RGB", (side + 2, side + 2), (255, 255, 255))
    white.paste(sq, ((side - sq.width) // 2 + 1, (side - sq.height) // 2 + 1))
    ImageDraw.floodfill(white, (0, 0), (255, 0, 255), thresh=90)
    mask = Image.new("L", white.size, 255)
    pm, pw = mask.load(), white.load()
    for y in range(white.height):
        for x in range(white.width):
            if pw[x, y] == (255, 0, 255):
                pm[x, y] = 0
    mask = mask.crop((1, 1, side + 1, side + 1)).filter(ImageFilter.MinFilter(3)).filter(
        ImageFilter.GaussianBlur(1.0))  # acik renkli kenar pikselleri kirp, yumusat
    icon = canvas.convert("RGBA")
    icon.putalpha(mask)
    icon = icon.resize((512, 512), Image.LANCZOS)
    icon.save(os.path.join(OUT, "icon.png"))
    icon.save(os.path.join(OUT, "icon.ico"), sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128),
                                                    (256, 256)])

    # --- katamaran: turuncu pikseller (sonar halkalari animasyonda kodla cizilir) ---
    rgb = canvas.convert("RGB")
    px = rgb.load()
    alpha = Image.new("L", rgb.size, 0)
    pa = alpha.load()
    for y in range(rgb.height):
        for x in range(rgb.width):
            r, g, b = px[x, y]
            o = (r - b - 60) / 90  # turuncu / sari: kirmizi mavi'den cok fazla
            if r > 120 and o > 0:
                pa[x, y] = min(255, int(o * 255))
    alpha = alpha.filter(ImageFilter.MaxFilter(3)).filter(ImageFilter.GaussianBlur(0.6))
    boat = rgb.convert("RGBA")
    boat.putalpha(alpha)
    bb = alpha.point(lambda v: 255 if v > 30 else 0).getbbox()
    boat = boat.crop(bb)
    boat.save(os.path.join(OUT, "boat.png"))

    # --- yazi: BAHR + konturlar / GCS ayri ---
    src = Image.open(word_path).convert("RGB")
    x0, y0, x1, y1 = bbox_of(src, navy)
    pad = 24
    crop = src.crop((max(0, x0 - pad), max(0, y0 - pad), min(src.width, x1 + pad), min(src.height, y1 + pad)))
    full = unblend(crop, navy)
    # GCS: alt %20'deki beyaz (renksiz, parlak) pikseller; konturlar mavi oldugu icin ayrilir
    gmask = Image.new("L", crop.size, 0)
    pg, pc = gmask.load(), crop.load()
    for y in range(int(crop.height * 0.78), crop.height):
        for x in range(crop.width):
            r, g, b = pc[x, y]
            if min(r, g, b) > 90 and max(r, g, b) - min(r, g, b) < 40:
                pg[x, y] = 255
    gmask = gmask.filter(ImageFilter.MaxFilter(13))  # harf parlamasi da GCS katmanina
    gcs = Image.new("RGBA", crop.size, (0, 0, 0, 0))
    gcs.paste(full, (0, 0), gmask)
    word = full.copy()
    word.paste((0, 0, 0, 0), (0, 0), gmask)
    word.save(os.path.join(OUT, "wordmark.png"))  # ayni boyut: animasyonda ust uste konur
    gcs.save(os.path.join(OUT, "gcs.png"))
    Image.alpha_composite(word, gcs).save(os.path.join(OUT, "wordmark_full.png"))
    print("ikon", icon.size, "tekne", boat.size, "yazi", word.size, "gcs bbox", gmask.getbbox())


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
