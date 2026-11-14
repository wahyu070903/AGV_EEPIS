#!/usr/bin/env bash
set -e

cd "$(dirname "$0")"

source /opt/ros/jazzy/setup.bash

if [ ! -d ".venv" ]; then
    python3 -m venv --system-site-packages .venv
fi

source .venv/bin/activate

sudo apt update
sudo apt install -y \
    python3-venv \
    python3-opencv \
    ros-jazzy-cv-bridge \
    ros-jazzy-sensor-msgs \
    ros-jazzy-std-msgs

python -m pip install "setuptools<80"

python -m pip install torch torchvision \
    --index-url https://pypi.jetson-ai-lab.io/jp6/cu126 \
    --extra-index-url https://pypi.org/simple

python -m pip install -r requirements.txt

echo "Instalasi selesai!"