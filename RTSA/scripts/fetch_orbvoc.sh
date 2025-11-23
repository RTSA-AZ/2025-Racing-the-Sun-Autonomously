#!/usr/bin/env bash
set -euo pipefail

# What: Download ORBvoc.txt if missing; validate size to avoid truncated downloads.
# Why: ORBvoc (~140 MB) should not live in Git; we fetch it on demand.

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT_DIR/rts_ws/src/rts_orbslam3/params/ORBvoc.txt"
mkdir -p "$(dirname "$DEST")"

urls=(
  "https://raw.githubusercontent.com/UZ-SLAMLab/ORB_SLAM2/master/Vocabulary/ORBvoc.txt"
)

for u in "${urls[@]}"; do
  echo "[+] Downloading ORBvoc.txt from $u"
  if curl -fL "$u" -o "$DEST"; then
    size=$(wc -c < "$DEST")
    if [ "$size" -gt 100000000 ]; then
      echo "[✓] Downloaded ORBvoc.txt to $DEST ($size bytes)"
      exit 0
    else
      echo "[!] Download too small ($size bytes); trying next source"
      rm -f "$DEST"
    fi
  fi
done

echo "[✗] Failed to download a full ORBvoc.txt; check URL or network." >&2
exit 1
