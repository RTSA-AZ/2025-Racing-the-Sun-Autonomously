
"""
edge_detection.py
=================
Edge‑detection processing pipeline for track videos (Lap1, SpeedTest1).

Usage examples:
    python edge_detection.py Lap1.mp4 Lap1_edges.mp4 --method canny
    python edge_detection.py SpeedTest1.mp4 SpeedTest1_edges.mp4 --method structured --model model.yml.gz
"""

import cv2
import numpy as np
import argparse
import os
from pathlib import Path

def process_video(input_path: str,
                  output_path: str,
                  method: str = "canny",
                  show: bool = False,
                  model_path: str | None = None) -> None:
    """Run edge detection frame‑by‑frame and write a side‑by‑side result video."""
    cap = cv2.VideoCapture(str(input_path))
    if not cap.isOpened():
        raise FileNotFoundError(f"Could not open {input_path}")

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    out = None

    # Optional model for structured edges
    sed = None
    if method == "structured":
        if model_path is None:
            raise ValueError("Structured edge detector needs --model path to model.yml.gz")
        if not Path(model_path).exists():
            raise FileNotFoundError(f"Model file not found: {model_path}")
        sed = cv2.ximgproc.createStructuredEdgeDetection(str(model_path))

    fps = cap.get(cv2.CAP_PROP_FPS)
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)

        if method == "canny":
            edges = cv2.Canny(blur, 50, 150)
        elif method == "sobel":
            grad_x = cv2.Sobel(blur, cv2.CV_16S, 1, 0, ksize=3)
            grad_y = cv2.Sobel(blur, cv2.CV_16S, 0, 1, ksize=3)
            absx = cv2.convertScaleAbs(grad_x)
            absy = cv2.convertScaleAbs(grad_y)
            edges = cv2.addWeighted(absx, 0.5, absy, 0.5, 0)
        elif method == "structured":
            # structured edge expects float RGB in [0,1]
            rgb_float = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB) / 255.0
            edges_float = sed.detectEdges(np.float32(rgb_float))
            edges = (edges_float * 255).astype(np.uint8)
        else:
            raise ValueError(f"Unknown method: {method}")

        # Stack original + edges for easy inspection
        edges_bgr = cv2.cvtColor(edges, cv2.COLOR_GRAY2BGR)
        combined = np.hstack((frame, edges_bgr))

        if out is None:
            h, w = combined.shape[:2]
            out = cv2.VideoWriter(str(output_path), fourcc, fps, (w, h))

        out.write(combined)

        if show:
            cv2.imshow("Edges", combined)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

    cap.release()
    if out:
        out.release()
    if show:
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="Edge‑detection on race‑track video")
    parser.add_argument("input", help="Input video file path (.mp4)")
    parser.add_argument("output", help="Output video path (.mp4)")
    parser.add_argument("--method",
                        default="canny",
                        choices=["canny", "sobel", "structured"],
                        help="Edge detection algorithm to apply")
    parser.add_argument("--model",
                        help="Path to model.yml.gz for structured edge detection (OpenCV ximgproc)")
    parser.add_argument("--show", action="store_true", help="Display frames while processing")
    args = parser.parse_args()

    process_video(args.input, args.output, args.method, args.show, args.model)


if __name__ == "__main__":
    main()
