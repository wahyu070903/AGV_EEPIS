#!/bin/bash

# ==========================================
# AGV EEPIS - RTAB-Map Map Saver
# ==========================================

WORKSPACE="$HOME/AGV_EEPIS"
MAP_DIR="$WORKSPACE/maps"

echo ""
echo "======================================"
echo "       AGV EEPIS - MAP SAVER"
echo "======================================"
echo ""
echo "Pilih jenis environment:"
echo ""
echo "  1. Real AGV"
echo "  2. Simulation"
echo ""

read -p "Pilihan [1/2]: " choice

case "$choice" in
    1)
        ENV="real"
        ;;
    2)
        ENV="sim"
        ;;
    *)
        echo "[ERROR] Pilihan tidak valid!"
        exit 1
        ;;
esac

# Direktori penyimpanan
SAVE_DIR="$MAP_DIR/$ENV"

# Buat direktori jika belum tersedia
mkdir -p "$SAVE_DIR"

echo ""
echo "Environment : $ENV"
echo "Save folder : $SAVE_DIR"
echo ""

# Input nama map
read -p "Nama map [agv_map]: " MAP_NAME
MAP_NAME=${MAP_NAME:-agv_map}

# Jalankan map saver
echo ""
echo "[INFO] Saving map..."

ros2 run nav2_map_server map_saver_cli \
    -f "$SAVE_DIR/$MAP_NAME" \
    --ros-args \
    -p map_subscribe_transient_local:=true \
    -p save_map_timeout:=10.0
# Periksa hasil
if [ $? -eq 0 ]; then
    echo ""
    echo "======================================"
    echo "          MAP SAVED SUCCESSFULLY"
    echo "======================================"
    echo ""
    echo "Location:"
    echo "$SAVE_DIR/"
    echo ""
    ls -lh "$SAVE_DIR/$MAP_NAME".*
else
    echo ""
    echo "[ERROR] Failed to save map!"
    exit 1
fi