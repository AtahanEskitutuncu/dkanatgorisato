#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"
sudo apt-get update
sudo apt-get install -y python3-venv python3-picamera2 python3-opencv python3-numpy \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install "pymavlink>=2.4.49,<3"

echo "Kurulum tamamlandı."
echo "  Seri port için: sudo usermod -aG dialout $USER  (sonra yeniden giriş)"
echo "  Çalıştırma:     .venv/bin/python main.py"
