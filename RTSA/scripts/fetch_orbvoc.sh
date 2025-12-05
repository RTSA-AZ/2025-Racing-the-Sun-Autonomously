#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DEST_DIR="$ROOT_DIR/rts_ws/src/rts_orbslam3/params"
DEST="$DEST_DIR/ORBvoc.txt"

mkdir -p "$DEST_DIR"

URL_BASE1="https://github.com"
URL_PATH1="/UZ-SLAMLab/ORB_SLAM3/raw/master/Vocabulary/ORBvoc.txt.tar.gz"

TMP_TAR="ORBvoc.txt.tar.gz"

echo "[+] Downloading ORBvoc.txt.tar.gz..."
curl -L "${URL_BASE1}${URL_PATH1}" -o "$TMP_TAR"

echo "[+] Extracting vocabulary..."
tar -xzf "$TMP_TAR" -C "$DEST_DIR"
rm "$TMP_TAR"

if [[ -f "$DEST" ]]; then
    size=$(wc -c < "$DEST")
    if [[ "$size" -gt 100000000 ]]; then
        echo "[✓] ORBvoc.txt downloaded successfully → $DEST"
        echo "    Size: $size bytes"
        exit 0
    else
        echo "[✗] ORBvoc.txt is too small ($size bytes)"
        exit 1
    fi
else
    echo "[✗] ORBvoc.txt not found after extraction."
    exit 1
fi
