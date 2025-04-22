# Edge‑Detection Pipeline

Detect track boundaries in on‑board race footage (Lap1, SpeedTest1) using OpenCV.

---

## File structure
| Path | Purpose |
|------|---------|
| `edge_detection.py` | Main script (Canny, Sobel, or Structured Forest) |
| `README.md` | This guide |

---

## 1  Quick start
```bash
python -m venv venv && source venv/bin/activate
pip install opencv-python opencv-contrib-python numpy gdown
```

---

## 2  Download the videos
### Single files
```bash
# Lap 1
gdown 1wbgE3VadTs6OfPvtoB0ii3fFbGPjM8-k -O Lap1.mp4
# SpeedTest 1
gdown 1CRGjhmZv2MxJ7bPHZYZtwY34wUp834VL -O SpeedTest1.mp4
```
### Whole folder (folder ID `1ehWaRlEMvVSvvzA1nFHC-sQtFQ2FD3U4`)
```bash
gdown --folder 1ehWaRlEMvVSvvzA1nFHC-sQtFQ2FD3U4
```

---

## 3  Run the script
| Command | What it does |
|---------|--------------|
| `python edge_detection.py Lap1.mp4 Lap1_edges.mp4 --method canny` | Fast Canny baseline |
| `python edge_detection.py SpeedTest1.mp4 SpeedTest1_edges.mp4 --method sobel` | Sobel gradient magnitude |
| `python edge_detection.py Lap1.mp4 Lap1_struct_edges.mp4 --method structured --model model.yml.gz` | Higher‑fidelity Structured Forest |

Add `--show` to preview live; press **q** to quit.

---

## 4  Tuning parameters
| Parameter | Description | Default |
|-----------|-------------|---------|
| `--method` | `canny` \| `sobel` \| `structured` | `canny` |
| *inside code* | Canny low / high thresholds | 50 / 150 |
| *inside code* | Gaussian blur kernel | (5, 5) |

---

## 5  Performance (1080 p)
* Apple M3 Pro: **Canny ≈ 48 fps**
* Structured Forest CPU: **≈ 15 fps**
* Structured Forest CUDA (RTX 2070): **> 80 fps**

---

## 6  Next steps
1. Polygon ROI to mask sky/stands.
2. Perspective (bird’s‑eye) warp.
3. Lane centerline → Pure‑Pursuit controller.

