"""Döner kanat görüntü işleme — komut satırı.

Örnekler:
  python3 main.py                                  # config.py ayarlarıyla (Pi Camera + Pixhawk seri port)
  python3 main.py --sitl                           # simülasyon: GStreamer kamera + udp:127.0.0.1:14540
  python3 main.py --kaynak video --kaynak-adres ucus.mp4 --telemetri-yok
  python3 main.py --kamera-test --kamera-kaydet    # masa testi, telemetri ve boyut kontrolü yok
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import config

BASE = Path(__file__).resolve().parent


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Döner kanat görüntü işleme: mavi altıgen / kırmızı üçgen")
    p.add_argument("--kaynak", choices=["picamera", "gstreamer", "video", "images", "webcam"],
                   default=None, help="Görüntü kaynağı (varsayılan: config.CAMERA_SOURCE)")
    p.add_argument("--kaynak-adres", default=None,
                   help="Video dosyası, fotoğraf klasörü, webcam numarası veya GStreamer boru hattı")
    p.add_argument("--connection", default=None, help="MAVLink bağlantısı (varsayılan: config.CONN_STR)")
    p.add_argument("--baud", type=int, default=None)
    p.add_argument("--sitl", action="store_true",
                   help="Simülasyon: kaynak=gstreamer, bağlantı=config.SITL_CONN, QGC video kapalı")
    p.add_argument("--telemetri-yok", action="store_true",
                   help="MAVLink'e bağlanma; sadece piksel tespitleri (konum/kilit yok)")
    p.add_argument("--kamera-test", action="store_true",
                   help="Masa testi: telemetri yok, boyut kontrolü kapalı")
    p.add_argument("--kamera-kaydet", action="store_true",
                   help="Yaklaşık saniyede bir ham kare kaydet (renk/pozlama kontrolü)")
    p.add_argument("--goster", action="store_true",
                   help="Tespitleri pencerede göster (masaüstü gerekir)")
    p.add_argument("--cikti", default=None, help="Çıktı klasörü (varsayılan: outputs)")
    p.add_argument("--sonuc-udp", default=None, metavar="IP:PORT",
                   help="Tespit ve kilitleri JSON satırı olarak bu adrese gönder")
    p.add_argument("--video-ip", default=None, help="QGC video IP (varsayılan: config)")
    p.add_argument("--video-port", type=int, default=None)
    p.add_argument("--video-kapat", action="store_true", help="QGC video yayınını kapat")
    p.add_argument("--sure", type=float, default=None, help="Bu kadar saniye sonra dur")
    p.add_argument("--kilitte-dur", action="store_true", help="İki hedef de kilitlenince dur")
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.sitl:
        config.CAMERA_SOURCE = "gstreamer"
    if args.kaynak:
        config.CAMERA_SOURCE = args.kaynak
    if args.kaynak_adres is not None:
        config.CAMERA_URI = args.kaynak_adres
    no_telemetry = args.telemetri_yok or args.kamera_test

    result_udp = None
    if args.sonuc_udp or config.RESULT_UDP_HOST:
        target = args.sonuc_udp or f"{config.RESULT_UDP_HOST}:{config.RESULT_UDP_PORT}"
        host, _, port = target.rpartition(":")
        if not host or not port.isdigit():
            print(f"--sonuc-udp IP:PORT biçiminde olmalı: {target!r}", file=sys.stderr)
            return 2
        result_udp = (host, int(port))

    video_host = None
    if config.VIDEO_STREAM_ENABLED and not args.video_kapat and not args.sitl:
        video_host = args.video_ip or config.VIDEO_STREAM_HOST
    elif args.video_ip and not args.video_kapat:
        video_host = args.video_ip

    vehicle = None
    if not no_telemetry:
        from vehicle import Px4Vehicle
        connection = args.connection or (config.SITL_CONN if args.sitl else config.CONN_STR)
        vehicle = Px4Vehicle(connection, args.baud or config.CONN_BAUD)
        print(f"MAVLink bağlantısı açılıyor: {connection}", flush=True)
        try:
            vehicle.connect()
        except Exception as exc:
            print(f"MAVLink bağlantısı kurulamadı: {exc}", file=sys.stderr)
            return 2

    from runtime import VisionSystem

    output_dir = Path(args.cikti) if args.cikti else BASE / "outputs"
    raw_dir = output_dir / "raw"
    save_every = max(1, int(round(config.CAMERA_FPS)))
    window = {"ok": args.goster}

    try:
        system = VisionSystem(
            output_dir, vehicle,
            use_size_gate=not args.kamera_test,
            video_host=video_host,
            video_port=args.video_port or config.VIDEO_STREAM_PORT,
            video_fps=config.VIDEO_STREAM_FPS,
            video_bitrate_kbps=config.VIDEO_STREAM_BITRATE_KBPS,
            result_udp=result_udp,
            on_lock=lambda lock: print(
                f"\nKİLİT {lock['color']} {lock['shape']}: lat={lock['lat']:.7f} "
                f"lon={lock['lon']:.7f} n={lock['samples']} spread={lock['spread_m']:.2f} m",
                flush=True))
    except Exception as exc:
        print(f"Görüntü sistemi kurulamadı: {exc}", file=sys.stderr)
        if vehicle is not None:
            vehicle.close()
        return 2

    raw_frames = None
    if args.kamera_kaydet or args.goster:
        raw_frames = _FrameTap(system)

    try:
        system.start()
    except Exception as exc:
        print(f"Başlatılamadı: {exc}", file=sys.stderr)
        if vehicle is not None:
            vehicle.close()
        return 2

    print(f"Görüntü işleme çalışıyor: kaynak={config.CAMERA_SOURCE} "
          f"telemetri={'yok' if vehicle is None else 'var'} çıktı={system.logger.root}  "
          "(Ctrl+C ile çık)", flush=True)
    started = time.monotonic()
    last_status = 0.0
    code = 0
    try:
        while True:
            if system.error is not None:
                print(f"\nKamera/işleme hatası: {system.error}", file=sys.stderr)
                code = 1
                break
            if system.finished or not system.running:
                print("\nKaynak bitti.", flush=True)
                break
            if args.sure is not None and time.monotonic() - started >= args.sure:
                break
            if args.kilitte_dur and system.all_locked():
                print("\nİki hedef de kilitlendi.", flush=True)
                break
            if raw_frames is not None:
                raw_frames.service(system, raw_dir if args.kamera_kaydet else None,
                                   save_every, window)
            now = time.monotonic()
            if now - last_status >= 1.0:
                last_status = now
                print(system.status_line(), end="\r", flush=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        print()
    finally:
        system.stop()
        if vehicle is not None:
            vehicle.close()
        if window.get("open"):
            try:
                import cv2
                cv2.destroyAllWindows()
            except Exception:
                pass
    locks = system.locks()
    print(f"Bitti. Kilitler: {', '.join(sorted(locks)) or 'yok'} — kayıtlar: {system.logger.root}")
    return code


class _FrameTap:
    """Keeps the newest frame for --kamera-kaydet / --goster (handled in the main thread)."""

    def __init__(self, system):
        self.frame = None
        self.seq = 0
        self.handled = 0
        previous = system.vision.frame_callback

        def tap(image):
            self.frame = image
            self.seq += 1
            if previous is not None:
                previous(image)

        system.vision.frame_callback = tap

    def service(self, system, raw_dir, save_every, window) -> None:
        if self.frame is None or self.seq == self.handled:
            return
        seq, image = self.seq, self.frame
        self.handled = seq
        try:
            import cv2
        except ImportError:
            return
        to_bgr = (lambda im: cv2.cvtColor(im, cv2.COLOR_RGB2BGR)) if config.CAMERA_INPUT_RGB \
            else (lambda im: im)
        if raw_dir is not None and (seq == 1 or seq % save_every == 0):
            raw_dir.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(raw_dir / f"camera_raw_{seq:07d}.jpg"), to_bgr(image))
        if window.get("ok"):
            # Same marking as the QGC video, so the window shows what referees see.
            shown = to_bgr(system.draw_overlay(
                image.copy(), _as_detections(system.latest_detections())))
            try:
                cv2.imshow("goruntu_isleme", shown)
                cv2.waitKey(1)
                window["open"] = True
            except cv2.error as exc:
                print(f"\nPencere açılamadı ({exc}); --goster kapatıldı.", flush=True)
                window["ok"] = False


def _as_detections(latest: dict) -> dict:
    """latest_detections() dicts -> objects draw_detections can draw."""
    import numpy as np
    from detector import Detection

    out = {}
    for color, items in latest.items():
        out[color] = []
        for d in items:
            corners = None if d["corners"] is None else np.array(d["corners"], np.float32)
            xs = [p[0] for p in d["corners"]] if d["corners"] else [d["px"][0]]
            ys = [p[1] for p in d["corners"]] if d["corners"] else [d["px"][1]]
            bbox = (int(min(xs)), int(min(ys)), int(max(xs) - min(xs)), int(max(ys) - min(ys)))
            out[color].append(Detection(color, d["px"][0], d["px"][1], d["confidence"],
                                        d["side_px"], bbox, corners, None, d["shape"]))
    return out


if __name__ == "__main__":
    raise SystemExit(main())
