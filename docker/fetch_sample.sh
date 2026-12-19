#!/usr/bin/env bash
# Fetch the SLABIM BIM, calibration files and ONE sensor session from the public Hugging Face mirror
# (https://huggingface.co/datasets/BobH62/SLABIM, no login). Rosbags and camera images are not kept.
# Usage: fetch_sample.sh <dest_dir> [session, default 4F_Region3 (5.9 GB, the smallest)]
set -euo pipefail
DEST=${1:?usage: fetch_sample.sh <dest_dir> [session]}
SESSION=${2:-4F_Region3}
HF=https://huggingface.co/datasets/BobH62/SLABIM/resolve/main
mkdir -p "$DEST/calibration_files" "$DEST/sensor_data"
cd "$DEST"
[ -d BIM ] || { curl -fSL -C - -o BIM.zip "$HF/BIM.zip" && unzip -q -o BIM.zip && rm -f BIM.zip; }
for f in cam_intrinsics.txt cam_to_lidar.txt; do
    curl -fsSL -o "calibration_files/$f" "$HF/calibration_files/$f"
done
if [ ! -d "sensor_data/$SESSION/submap" ]; then
    curl -fSL -C - -o "sensor_data/$SESSION.zip" "$HF/sensor_data/$SESSION.zip"
    (cd sensor_data && unzip -q -o "$SESSION.zip" -x "*/rosbag/*" "*/images/data/*" && rm -f "$SESSION.zip")
fi
echo "[fetch] done: $DEST/BIM, $DEST/sensor_data/$SESSION"
