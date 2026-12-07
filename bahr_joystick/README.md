# BAHR-GCS (bahr_joystick)

BAHR otonom batimetri katamaranının sahada kullanılan kontrol yazılımı:

- `pc/` — Windows yer kontrol arayüzü (harita, alan taraması planı, çalışmalar, kamera, NTRIP/RTK, oturum kaydı)
- `pi/` — Raspberry Pi'de çalışan tekne servisi (`boat_control.py`, systemd birimleri, testler)
- `tools/` — benzetim tekne, sahte NTRIP sunucusu, kayıt / ölçüm analiz araçları

## Arayüzü kurma ve çalıştırma (Windows)

1. [Python 3.10 veya üstünü](https://www.python.org/downloads/) kur. Kurarken **"Add python.exe to PATH"** kutusunu işaretle.
2. Bu klasördeki **`kurulum.bat`** dosyasına çift tıkla. `.venv` adlı bir sanal ortam oluşturulur ve gerekli paketler (`pc/requirements.txt`) kurulur. İlk kurulum birkaç dakika sürer.
3. **`run.bat`** ile arayüzü aç.

Ek ayarlar `run.bat`'a aynen geçer:

```bat
run.bat --host 192.168.3.14      :: Pi ev Wi-Fi'de (varsayılan 10.43.0.1, kablo / radyo)
run.bat --map tk                 :: WebView2 yoksa yedek harita
run.bat --no-splash              :: açılış animasyonunu atla
```

Leaflet haritası için Microsoft Edge WebView2 Runtime gerekir (Windows 11'de hazır gelir; `kurulum.bat` yoksa uyarır).

### Tekne olmadan denemek

```bat
.venv\Scripts\python.exe tools\sim_boat_server.py
run.bat --host 127.0.0.1 --port 5011
```

## Testler

```bat
cd pc && ..\.venv\Scripts\python.exe -m unittest discover -s tests
cd pi && ..\.venv\Scripts\python.exe -m unittest discover -s tests
```

Saha verisi (`logs/`, `surveys/`, `projects/`, `plans/`) depoya eklenmez.
