<p align="center">
  <img src="docs/img/banner.png" alt="BAHR GCS" width="760">
</p>

<p align="center">
  <b>Bathymetric Autonomous Hydrographic Reconnaissance</b><br>
  Göl ve göletlerde su altı derinlik haritası çıkaran otonom katamaran ve yer kontrol istasyonu
</p>

<p align="center">
  <img alt="Python" src="https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white">
  <img alt="Windows" src="https://img.shields.io/badge/GCS-Windows-0078D6?logo=windows&logoColor=white">
  <img alt="Raspberry Pi" src="https://img.shields.io/badge/Tekne-Raspberry%20Pi%204-A22846?logo=raspberrypi&logoColor=white">
  <img alt="RTK" src="https://img.shields.io/badge/GNSS-RTK%20%2B%20NTRIP-2ea043">
  <img alt="Lisans" src="https://img.shields.io/badge/lisans-MIT-lightgrey">
</p>

<p align="center">
  <img src="docs/img/splash.gif" alt="BAHR-GCS açılış animasyonu" width="520">
</p>

---

## Ne işe yarar?

**BAHR**, küçük bir katamaranı bir gölet ya da baraj göletinde planlanan hatlar boyunca **kendi kendine** yürütür.
Tekne ilerlerken iskandil (Garmin echoMAP) derinliği ölçer, her ölçüm **RTK konumuyla** (santimetre düzeyinde)
eşleştirilip kaydedilir. Sonuç, sahadan dönmeden haritada renkli noktalar olarak görülen bir **batimetri haritasıdır**.

Kullanıcı tarafında yapılacaklar:

1. Haritada ölçülecek alanın köşelerini tıklar, hat aralığını seçer.
2. **Başlat**'a basar. Tekne hatları sırayla tarar, hat sonlarında U dönüşü yapar, işaretlenen engellerin etrafından dolanır.
3. Her sefer çalışmanın altında ayrı saklanır; aynı gölete başka bir gün tekrar gidilip ölçüm eklenebilir.

Tekne istenirse joystick ya da fareyle elle de sürülebilir; bağlantı koparsa motorlar anında durur.

## Ekran görüntüleri

**Alan taraması sürerken:** rota, derinliğe göre renklenen ölçüm noktaları, sağ altta IMU'dan canlı 3B tekne, sağda görev adımları.

![Alan taraması](docs/img/survey.png)

<table>
  <tr>
    <td width="50%"><b>Plan</b>: köşeler ve hat uçları sürüklenerek düzenlenir; mavi yaylar ölçüm yapılmayan U dönüşleri<br><img src="docs/img/plan.png" alt="Plan"></td>
    <td width="50%"><b>Açılış ekranı</b>: çalışmalar, yeni çalışma, Pi bağlantı durumu<br><img src="docs/img/start.png" alt="Açılış ekranı"></td>
  </tr>
</table>

<p align="center">
  <b>Ayarlar</b>: elle sürüş (sanal joystick, yön tutma) ve RTK düzeltmesi için NTRIP istemcisi<br>
  <img src="docs/img/settings.png" alt="Ayarlar" width="720">
</p>

> Görüntüler benzetim tekneyle (`tools/sim_boat_server.py`) alınmıştır; kamera kartı bu yüzden boş.

## Özellikler

**Yer kontrol istasyonu (Windows, `bahr_joystick/pc`)**

- Uydu görüntülü Leaflet haritası: tekne, iz, rota, hat numaraları, derinlik renk ölçeği
- Alan taraması planlayıcı: hat aralığı, ölçüm aralığı, seyir gazı, otomatik ya da elle hat yönü, U dönüşü yarıçapı
- Engeller: teknenin bulunduğu yeri tek tıkla engel işaretle, rota etrafından dolansın
- **Buradan devam**: tekne bir yere takılıp elle kurtarılınca haritada tıklanan noktadan göreve devam
- Çalışmalar: plan + her ölçüm seferi ayrı CSV; eski ölçümler içe aktarılabilir, seferler haritada karşılaştırılır
- Üst çubukta canlı telemetri: hız, burun yönü, derinlik, su sıcaklığı, uydu sayısı, RTK durumu
- NTRIP istemcisi: RTK düzeltmesini internetten alıp tekneye iletir (kullanıcı adı / şifre diske yazılmaz)
- Kamera yayını (H.264), elle sürüş (Logitech Extreme 3D Pro ya da fare), yön tutma
- Her oturumun telemetrisi ve olayları `logs/sessions/` altına kaydedilir

**Tekne (Raspberry Pi 4, `bahr_joystick/pi`)**

- `boat_control.py`: 10 Hz UDP komut/durum, diferansiyel itki karıştırıcı, rampa ve yön değişiminde nötr bekleme
- Güvenlik: 0,5 s komut gelmezse DISARM; ARM yalnızca joystick ortadayken ve önce DISARM görüldükten sonra
- Çift antenli RTK GNSS + BNO086 IMU yön füzyonu (GNSS kesilince IMU ile sürdürülür)
- Hat takibi (ILOS), U dönüşleri, engel dolanma, "40 sn ilerleyemedi" algılama, kaldığı yerden devam
- echoMAP derinliği ölçüm noktası olarak konumla birlikte kaydedilir

## Donanım

| Parça | Kullanılan |
|---|---|
| Bilgisayar (tekne) | Raspberry Pi 4 |
| GNSS | SweGeo RTD100 (Bynav), çift antenli RTK: konum + yön |
| IMU | BNO086 (I2C) |
| İskandil | Garmin echoMAP 42cv (NMEA DPT/MTW) |
| Tahrik | 2 × çift yönlü ESC, diferansiyel itki (GPIO18/19 donanım PWM) |
| Kamera | Logitech C270 → H.264 → TCP 5600 |
| Haberleşme | MikroTik radyo bağlantısı (Pi: `10.43.0.1`) |
| Yer istasyonu | Windows dizüstü + Logitech Extreme 3D Pro (isteğe bağlı) |

## Mimari

```
  NTRIP sunucusu ──RTCM──┐
                         ▼
 ┌──────────────────────────────┐   UDP 5005, JSON, 10 Hz   ┌────────────────────────────────┐
 │ BAHR-GCS (Windows)           │ ◄───────────────────────► │ boat_control.py (Raspberry Pi) │
 │ harita · plan · çalışmalar   │   UDP 5006: RTCM          │ görev · yön füzyonu · güvenlik │
 │ NTRIP · kamera · kayıt       │ ◄──── TCP 5600: video ─── │                                │
 └──────────────────────────────┘                           └──┬──────┬──────┬──────┬────────┘
                                                               │      │      │      │
                                                          GNSS (seri) IMU   echoMAP  ESC PWM
                                                                      (I2C) (USB)    sol / sağ
```

## Kurulum

### Yer kontrol istasyonu (Windows)

1. [Python 3.10+](https://www.python.org/downloads/) kur; **"Add python.exe to PATH"** işaretli olsun.
2. Depoyu indir (`git clone https://github.com/oguzcanvur/bahr-pilot.git` ya da **Code → Download ZIP**).
3. `bahr_joystick\kurulum.bat` dosyasına çift tıkla. Sanal ortam ve paketler kurulur (ilk sefer ~2 dk).
4. `bahr_joystick\run.bat` ile aç.

```bat
run.bat --host 192.168.3.14   :: Pi başka bir ağdaysa (varsayılan 10.43.0.1)
run.bat --map tk              :: WebView2 yoksa yedek harita
```

### Tekne olmadan denemek

Gerçek `boat_control.py`'yi PC'de sanal bir tekneyle çalıştırır; plan, tarama ve kayıt uçtan uca denenebilir.

```bat
cd bahr_joystick
.venv\Scripts\python.exe tools\sim_boat_server.py
run.bat --host 127.0.0.1 --port 5011
```

### Tekne (Raspberry Pi)

```bash
# Pi'de: kod ~/bahr-boat altında
mkdir -p ~/bahr-boat && cd ~/bahr-boat      # bahr_joystick/pi içeriğini buraya kopyala
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
sudo cp systemd/bahr-boat.service systemd/bahr-camera.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now bahr-boat bahr-camera
journalctl -u bahr-boat -f
```

Donanım PWM için `/boot/firmware/config.txt` içinde `dtoverlay=pwm-2chan` gerekir.
`boat_control.py --pwm` olmadan **kuru çalışma** modunda başlar (motorlara hiçbir şey yazılmaz).

## Testler

```bat
cd bahr_joystick\pc && ..\.venv\Scripts\python.exe -m unittest discover -s tests
cd bahr_joystick\pi && ..\.venv\Scripts\python.exe -m unittest discover -s tests
```

Tamamı donanımsız çalışır (PC: 42, Pi: 71 test).

## Sahadan

5 Aralık 2026 gölet denemesinin kayıtlarından:

| | Hız |
|---|---|
| Tam gaz, düz giderken | ~0,9–0,95 m/s (≈ 3,3 km/sa) |
| Alan taraması, %30 seyir gazı | ~0,64 m/s |

Toplam ~27 dakika otomatik tarama yapıldı. Pervanenin şamandıra halatına takılması, bu denemeden sonra
**buradan devam** özelliğinin eklenmesine yol açtı.

## Depo yapısı

```
bahr_joystick/        sahada kullanılan sistem
├── pc/               Windows yer kontrol istasyonu (BAHR-GCS)
│   ├── joystick_gui.py   ana arayüz
│   ├── web/map.html      Leaflet haritası
│   ├── survey_plan.py    alan taraması planlayıcı
│   └── projects.py       çalışmalar ve ölçüm seferleri
├── pi/               Raspberry Pi tekne servisi + systemd birimleri
├── tools/            benzetim tekne, sahte NTRIP sunucusu, analiz araçları
├── kurulum.bat       tek tıkla kurulum
└── run.bat           çalıştır
bahr_pilot/, firmware/  MAVLink otopilot prototipi (Pi + STM32), bkz. docs/BAHR_PILOT.md
docs/                 mimari notlar, protokoller, ekran görüntüleri
```

`bahr_pilot/` ve `firmware/reflex/`, ArduPilot yerine geçmesi planlanan Pi + STM32 Nucleo tabanlı MAVLink
otopilotunun ilk sürümüdür (şimdilik simülasyonda doğrulandı). Ayrıntılar: [docs/BAHR_PILOT.md](docs/BAHR_PILOT.md).

## İlgili depolar

- [bahr-gcs](https://github.com/oguzcanvur/bahr-gcs): MAVLink tabanlı ilk yer istasyonu
- [bahr-sonarview](https://github.com/oguzcanvur/bahr-sonarview): Garmin sonar kayıtları (.RSD) için masaüstü analiz programı

## Lisans

MIT, bkz. [LICENSE](LICENSE).
