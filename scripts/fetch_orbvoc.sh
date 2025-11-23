#!/usr/bin/env bash
set -euo pipefail

# What: Download ORBvoc.txt if missing; validate size to avoid truncated downloads.
# Why: ORBvoc (~140 MB) should not live in Git; we fetch it on demand.

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DEST_DIR="$ROOT_DIR/rts_ws/src/rts_orbslam3/params"
DEST="$DEST_DIR/ORBvoc.txt"
mkdir -p "$DEST_DIR"

tmpdir="$(mktemp -d)"
trap 'rm -rf "$tmpdir"' EXIT

sources=(
  "https://github.com/UZ-SLAMLab/ORB_SLAM3/raw/master/Vocabulary/ORBvoc.txt.tar.gz::tar"
  "https://raw.githubusercontent.com/UZ-SLAMLab/ORB_SLAM2/master/Vocabulary/ORBvoc.txt::plain"
)

for entry in "${sources[@]}"; do
  IFS="::" read -r url kind <<<"$entry"
  echo "[+] Downloading ORBvoc.txt from $url"
  tmpfile="$tmpdir/orbvoc"
  if curl -fL "$url" -o "$tmpfile"; then
    if [[ "$kind" == "tar" ]]; then
      if tar -xzf "$tmpfile" -C "$DEST_DIR"; then
        :
      else
        echo "[!] Failed to extract tarball; trying next source"
        rm -f "$tmpfile"
        continue
      fi
    else
      mv "$tmpfile" "$DEST"
    fi

    if [[ -f "$DEST" ]]; then
      size=$(wc -c < "$DEST")
      if [ "$size" -gt 100000000 ]; then
        echo "[✓] Downloaded ORBvoc.txt to $DEST ($size bytes)"
        exit 0
      else
        echo "[!] Download too small ($size bytes); trying next source"
        rm -f "$DEST"
      fi
    fi
  fi
done

echo "[✗] Failed to download a full ORBvoc.txt; check URL or network." >&2
exit 1
