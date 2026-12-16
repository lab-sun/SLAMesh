#!/bin/bash
# Fetch KITTI odometry sequence 04 in the layout SLAMesh reads:
#   $DATA/sequences/04/velodyne/000000.bin ... 000270.bin   and   $DATA/poses/04.txt
# KITTI odometry seq 04 == KITTI raw 2011_09_30_drive_0016_sync, frames 0..270 (identical Velodyne scans).
# Public KITTI S3 mirror, no account needed: raw drive zip (1.13 GB) + data_odometry_poses.zip (1.3 MB).
set -euo pipefail
DATA=${DATA:-/data}
RAW=2011_09_30_drive_0016
URL=https://s3.eu-central-1.amazonaws.com/avg-kitti
OUT=$DATA/sequences/04/velodyne
if [ -s "$OUT/000270.bin" ] && [ -s "$DATA/poses/04.txt" ]; then echo "[fetch] KITTI 04 ready in $DATA"; exit 0; fi
DL=$(mktemp -d)
trap 'rm -rf "$DL"' EXIT
mkdir -p "$OUT" "$DATA/poses"
echo "[fetch] downloading data_odometry_poses.zip and ${RAW}_sync.zip (1.13 GB)"
wget -q "$URL/data_odometry_poses.zip" -O "$DL/poses.zip"
wget -q "$URL/raw_data/$RAW/${RAW}_sync.zip" -O "$DL/raw.zip"
unzip -q -o -j "$DL/poses.zip" "dataset/poses/04.txt" -d "$DATA/poses"
unzip -q -o "$DL/raw.zip" "2011_09_30/${RAW}_sync/velodyne_points/data/*" -d "$DL"
V=$DL/2011_09_30/${RAW}_sync/velodyne_points/data
n=$(wc -l < "$DATA/poses/04.txt")
for i in $(seq 0 $((n - 1))); do mv "$V/$(printf %010d "$i").bin" "$OUT/$(printf %06d "$i").bin"; done
echo "[fetch] seq 04: $(ls "$OUT" | wc -l) scans, $n GT poses"
