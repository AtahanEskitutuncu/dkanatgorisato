"""Döner kanat görüntü işleme ayarları.

Değerler sabit kanat TEST V2 config.py'den alındı; döner kanat için değişenler
yanlarında belirtildi. Koda dokunmadan buradan değiştirilir.
"""

# --------------------------------------------------------------------------
# Görüntü kaynağı
# --------------------------------------------------------------------------
# "picamera"  : Raspberry Pi Camera 3 (picamera2)      -> araç üstünde
# "gstreamer" : GStreamer boru hattı (örn. simülasyon kamerası UDP/H.264)
# "video"     : video dosyası          (CAMERA_URI = dosya yolu)
# "images"    : fotoğraf klasörü       (CAMERA_URI = klasör yolu)
# "webcam"    : bilgisayar kamerası    (CAMERA_URI = cihaz numarası, örn. "0")
CAMERA_SOURCE = "picamera"
CAMERA_URI = ""

# Simülasyon kamera yayını için varsayılan GStreamer girişi (PX4 + Gazebo
# kamerası genelde H.264'ü UDP 5600'e yayınlar). CAMERA_SOURCE="gstreamer"
# ve CAMERA_URI boşsa bu kullanılır.
GSTREAMER_INPUT_PIPELINE = (
    "udpsrc port=5600 caps=application/x-rtp,media=video,clock-rate=90000,"
    "encoding-name=H264,payload=96 ! rtph264depay ! h264parse ! avdec_h264 ! "
    "videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false"
)

# Kare boyutu. Kaynak farklı boyutta kare verirse bu boyuta ölçeklenir.
# HFOV/VFOV mutlaka kullanılan kameranınki olmalı (simülasyonda simülasyon
# kamerasınınki).
FRAME_W = 640
FRAME_H = 480
CAMERA_FPS = 40
HFOV_DEG = 52.0          # seçilen libcamera kırpmasına göre kalibre edilmeli
VFOV_DEG = 41.0

# Picamera2 RGB888 ve OpenCV kaynakları B, G, R sıralı dizi verir.
CAMERA_INPUT_RGB = False

# --------------------------------------------------------------------------
# Kamera zamanlama ve montaj kalibrasyonu (pasif varsayılanlar; tasarım
# belli olunca ayarlanacak)
# --------------------------------------------------------------------------
CAM_LATENCY_S = 0.10             # kamera zaman damgası yoksa kullanılan gecikme
CAM_YAW_OFFSET_DEG = 0.0
CAM_EXTRINSICS_RPY_DEG = None    # (roll, pitch, yaw) derece; None -> (0, 0, CAM_YAW_OFFSET_DEG)
CAM_DIST_COEFFS = None           # (k1, k2, p1, p2, k3); None -> bozulma yok
CAM_MIRRORED = False

# --------------------------------------------------------------------------
# Hedefler (döner kanat)
# --------------------------------------------------------------------------
TARGET_SHAPES = {"blue": "hexagon", "red": "triangle"}
TARGET_SIZE_M = {"blue": 2.0, "red": 1.0}     # kenar uzunluğu, metre
VISION_NOMINAL_AGL_M = 20.0                   # telemetri irtifası yoksa kullanılır

# --------------------------------------------------------------------------
# Renk: None -> detector.py içindeki COLOR_PROFILES (turuncu kırmızı sayılır).
# Simülasyonda renkler farklı görünürse aynı yapıda bir sözlük verilebilir:
# {"red": {"low": [...], "normal": [...], "high": [...]}, "blue": {...}}
# --------------------------------------------------------------------------
COLOR_PROFILES = None

# --------------------------------------------------------------------------
# Şekil ve tespit eşikleri
# --------------------------------------------------------------------------
SHAPE_ANGLE_TOL_DEG = 25.0
SHAPE_SIDE_RATIO_MAX = 1.6
SHAPE_CIRCLE_FILL_WIN = {"hexagon": (0.65, 0.93), "triangle": (0.30, 0.76)}
SHAPE_TRIANGLE_FILL_MIN = 0.75
SHAPE_SOLIDITY_MIN = 0.85

DET_MIN_PX = 16                  # minimum kenar için sabit taban (px)
DET_SIZE_GATE = (0.45, 2.00)     # beklenen kenarın %45..%200'ü
DET_MIN_CONF = 45.0
DET_MIN_SATURATION = 90

# --------------------------------------------------------------------------
# Konum hesabı ve kilit (sabit kanatla aynı)
# --------------------------------------------------------------------------
GEO_MAX_ROLL_DEG = 22.0
GEO_MAX_PITCH_DEG = 18.0
GEO_MIN_AGL_M = 12.0
GEO_MIN_SAMPLES = 15
GEO_MAX_SPREAD_M = 6.0
GEO_CLUSTER_RADIUS_M = 8.0
GEO_DOMINANCE = 1.8

# --------------------------------------------------------------------------
# MAVLink telemetri
# --------------------------------------------------------------------------
CONN_STR = "/dev/ttyAMA0"
CONN_BAUD = 921600
SITL_CONN = "udp:127.0.0.1:14540"
TELEMETRY_MAX_AGE_S = 0.25
TELEMETRY_SAMPLE_HZ = 20.0       # telemetri tamponuna örnek ekleme hızı

# --------------------------------------------------------------------------
# Kayıt ve çıktılar
# --------------------------------------------------------------------------
EVIDENCE_DIR = "outputs/logs"
DETECTION_EVIDENCE_PERIOD_S = 1.0
JPEG_QUALITY = 85
SEND_STATUSTEXT = True           # kilitte QGC'ye mesaj gönder

# Sonuçların UDP ile JSON satırı olarak gönderilmesi (None -> kapalı)
RESULT_UDP_HOST = None
RESULT_UDP_PORT = 14600

# QGC video yayını
VIDEO_STREAM_ENABLED = True
VIDEO_STREAM_HOST = "10.233.170.78"   # görev günü QGC bilgisayarının IP'si
VIDEO_STREAM_PORT = 5600
VIDEO_STREAM_FPS = 15
VIDEO_STREAM_BITRATE_KBPS = 1000
