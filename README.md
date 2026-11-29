# Döner kanat görüntü işleme

Mavi düzgün altıgen (kenar 2 m) ve kırmızı eşkenar üçgen (kenar 1 m) hedefleri bulur,
yerdeki konumlarını hesaplar ve kilitler. Kendi başına çalışır. Aracı hiçbir zaman
komut göndererek yönetmez: MAVLink'ten sadece telemetri okur ve kilit anında
STATUSTEXT mesajı gönderir.

## Modüller

Aynı görevi yapan modüller sabit kanat TEST V2'deki isimleri taşır.

| Modül | Görev |
|---|---|
| `config.py` | Bütün ayarlar (görüntü kaynağı, kamera, hedefler, eşikler, bağlantı, çıktılar) |
| `detector.py` | Renk maskesi + şekil kontrolü: mavide altıgen, kırmızıda üçgen |
| `camera.py` | Görüntü kaynakları (Pi Camera 3, GStreamer, video, fotoğraf klasörü, webcam), işleme thread'i, QGC video yayını, kanıt kaydı |
| `geolocation.py` | Pikselden yer koordinatına izdüşüm, telemetri tamponu, hedef kümeleme ve kilit |
| `geometry.py` | Yerel kuzey/doğu koordinatları, enlem/boylam dönüşümü |
| `vehicle.py` | MAVLink telemetri okuyucu (sadece okuma + STATUSTEXT) |
| `runtime.py` | `VisionSystem`: hepsini birleştiren sınıf (Python'dan kullanım için) |
| `main.py` | Komut satırından çalıştırma |

## Kurulum

Raspberry Pi:

```bash
chmod +x kurulum_rpi.sh
./kurulum_rpi.sh
```

Bilgisayar (simülasyon / video ile çalışma):

```bash
pip install numpy pymavlink opencv-python
```

Simülasyon kamerasını GStreamer ile okumak için OpenCV'nin GStreamer desteği gerekir.
pip'teki `opencv-python`'da bu destek yoktur. Ubuntu'da `sudo apt install python3-opencv
gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav` ile kurulan OpenCV'de vardır.

## Çalıştırma

```bash
# Araçta: Pi Camera 3 + Pixhawk seri port (config.py ayarlarıyla)
.venv/bin/python main.py

# Simülasyon: GStreamer kamera yayını + udp:127.0.0.1:14540
python3 main.py --sitl

# Simülasyon, farklı MAVLink portu
python3 main.py --sitl --connection udp:127.0.0.1:14541

# Video dosyası, telemetrisiz (sadece piksel tespitleri)
python3 main.py --kaynak video --kaynak-adres ucus.mp4 --telemetri-yok

# Fotoğraf klasörü, pencerede göster
python3 main.py --kaynak images --kaynak-adres kareler/ --telemetri-yok --goster

# Masa testi: telemetri yok, boyut kontrolü kapalı, ham kareleri kaydet
.venv/bin/python main.py --kamera-test --kamera-kaydet
```

Diğer seçenekler: `python3 main.py --help`.
`--kilitte-dur` iki hedef de kilitlenince, `--sure 120` 120 saniye sonra durdurur.

### Simülasyonda dikkat

* `config.py` içinde `HFOV_DEG`, `VFOV_DEG` simülasyon kamerasınınki olmalı. Kaynak farklı
  boyutta kare verirse `FRAME_W` x `FRAME_H` boyutuna ölçeklenir; görüş açısı değişmez.
* Simülasyon kamera yayını varsayılan olarak UDP 5600'den okunur
  (`GSTREAMER_INPUT_PIPELINE`). Farklıysa `--kaynak-adres "<boru hattı>"` ile verilir.
* `--sitl` QGC video yayınını kapatır, çünkü o da 5600 portunu kullanır.
* Otonom kodu da 14540'ı dinliyorsa iki program aynı portu açamaz; görüntü işlemeye ayrı bir
  port verilmeli (PX4'te ek bir MAVLink örneği ya da mavlink-router ile).
* Renkler simülasyonda farklı görünürse `config.COLOR_PROFILES` ile ayrı bir renk profili verilebilir.

## Çıktılar

Her çalıştırma `outputs/logs/<tarih_saat>/` altında bir klasör açar:

| Çıktı | İçerik |
|---|---|
| `events.jsonl` | Olay günlüğü: `VISION_START`, her tespit için `DETECTION`, `TARGET_LOCK`, `VISION_STOP` |
| `locks.json` | Kilitlenen hedefler (her kilitte güncellenir) |
| `<kare>_<renk>.jpg` | İşaretlenmiş kanıt görüntüleri (her renk için saniyede en fazla bir) |
| `outputs/raw/` | `--kamera-kaydet` ile ham kareler |

Kilit kaydının alanları:

```json
{"color": "red", "shape": "triangle", "lat": 39.9, "lon": 32.8,
 "n_m": 12.3, "e_m": -4.5, "covariance_m2": [[0.01, 0.0], [0.0, 0.01]],
 "samples": 15, "spread_m": 0.4, "dominance": null,
 "time_start_s": 1234.5, "time_end_s": 1236.1}
```

`n_m`/`e_m`: başlangıçtaki home konumuna göre kuzey/doğu (metre). `dominance: null`:
sahada tek aday küme var (sınırsız baskınlık).

Kilit anında QGC'ye `V2 RED LOCK n=15 spread=0.4m` mesajı gider (`SEND_STATUSTEXT`).

### QGC video yayını

Hakemlerin tespiti yer istasyonundan izleyebilmesi için QGC'ye giden videoda:

* tespit edilen altıgen ve üçgen sarı çerçeveyle, merkezleri artı işaretiyle işaretlenir,
* her hedefin üstünde adı ve güven skoru yazar (`MAVI ALTIGEN 88%`),
* sol üstte tespitin açık/kapalı olduğu ve her hedefin kilit durumu görünür.

Kareler (sabit kanat hedefleri) işaretlenmez. Çizim video thread'inde ve sadece gönderilen
karelerde yapılır, tespit hızını etkilemez. `--goster` penceresi ve kanıt görüntüleri aynı
işaretlemeyi kullanır.

`--sonuc-udp IP:PORT` verilirse her tespit (`"type": "detection"`) ve kilit
(`"type": "lock"`) aynı alanlarla JSON satırı olarak UDP'ye gönderilir.

## Python'dan kullanım

```python
from vehicle import Px4Vehicle
from runtime import VisionSystem

vehicle = Px4Vehicle("udp:127.0.0.1:14540")
vehicle.connect()

system = VisionSystem("outputs", vehicle,
                      on_lock=lambda lock: print("kilit", lock["color"], lock["lat"], lock["lon"]))
system.start()            # enabled=False ile başlatılıp system.enable() ile açılabilir

# ... tarama ...
locks = system.locks()    # {"blue": {...}, "red": {...}}
if system.all_locked():
    ...

system.stop()
vehicle.close()
```

`vehicle` yerine `telemetry()` ve `statustext()` metotları olan herhangi bir nesne de verilebilir
(`telemetry()`, `vehicle.Telemetry` alanlarını döndürmeli). `vehicle=None` ile sadece piksel
tespitleri üretilir (`latest_detections()`, `on_detection`).
