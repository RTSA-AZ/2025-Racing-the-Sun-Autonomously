EDGE‑DETECTION PIPELINE
=======================

Detect track boundaries in on‑board race footage (Lap1, SpeedTest1) using OpenCV.

FILES
-----
  edge_detection.py    Main script

--------------------------------------------------------------------
1. QUICK START
--------------------------------------------------------------------
> Create & activate a virtual environment
  python -m venv venv
  source venv/bin/activate

> Install requirements
  pip install opencv-python opencv-contrib-python numpy gdown

--------------------------------------------------------------------
2. GET THE VIDEOS
--------------------------------------------------------------------
Single files:
  gdown <Lap1 FILE_ID>       -O Lap1.mp4
  gdown <SpeedTest1 FILE_ID> -O SpeedTest1.mp4

Whole folder (ID 1ehWaRlEMvVSvvzA1nFHC-sQtFQ2FD3U4):
  gdown --folder 1ehWaRlEMvVSvvzA1nFHC-sQtFQ2FD3U4

--------------------------------------------------------------------
3. RUN THE SCRIPT
--------------------------------------------------------------------
Canny (fast baseline):
  python edge_detection.py Lap1.mp4 Lap1_edges.mp4 --method canny

Sobel (gradient magnitude):
  python edge_detection.py SpeedTest1.mp4 SpeedTest1_edges.mp4 --method sobel

Structured Forest (high‑quality):
  python edge_detection.py Lap1.mp4 Lap1_struct_edges.mp4 --method structured --model model.yml.gz

Add "--show" to display live video; press "q" to quit.

--------------------------------------------------------------------
4. TUNE PARAMETERS
--------------------------------------------------------------------
Flag        Description                     Default
-----       -----------                     -------
--method    canny | sobel | structured      canny
Canny low   first threshold in script       50
Canny high  second threshold                150
Blur size   cv2.GaussianBlur kernel        (5,5)

--------------------------------------------------------------------
5. PERFORMANCE (1080p)
--------------------------------------------------------------------
• Apple M3 Pro: Canny ≈ 48 fps
• Structured Forest CPU ≈ 15 fps
• Structured Forest CUDA (RTX 2070) > 80 fps

--------------------------------------------------------------------
6. NEXT STEPS
--------------------------------------------------------------------
• Polygon ROI to mask sky/stands
• Perspective (bird’s‑eye) warp
• Lane centerline extraction → Pure‑Pursuit controller

