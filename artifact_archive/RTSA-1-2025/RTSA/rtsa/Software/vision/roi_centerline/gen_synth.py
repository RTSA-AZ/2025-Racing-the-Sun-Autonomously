import cv2, numpy as np
from pathlib import Path

if __name__ == "__main__":
    w,h = 640,480
    fps=30
    frames=180
    Path('.').mkdir(parents=True, exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    out = cv2.VideoWriter('synth_lane.mp4', fourcc, fps, (w,h))
    for i in range(frames):
        img = np.zeros((h,w,3), dtype=np.uint8)
        # draw road edges (white)
        x_left = int(120 + (220-120)*(i/frames))
        x_right = int(520 + (420-520)*(i/frames))
        cv2.line(img, (x_left,h), (x_left,0), (255,255,255), 4)
        cv2.line(img, (x_right,h), (x_right,0), (255,255,255), 4)
        # slight noise
        noise = (np.random.randn(h,w,1)*10).astype(np.int16)
        img = np.clip(img.astype(np.int16)+noise,0,255).astype(np.uint8)
        out.write(img)
    out.release()
    print('wrote synth_lane.mp4')

