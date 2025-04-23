import cv2 as cv
from picamera2 import Picamera2
from gpiozero import LED, Button
from time import sleep
import datetime
import os
import numpy as np
import argparse
from pathlib import Path


# Initialize an LED connected to GPIO pin 17 and a button connected to GPIO pin 18
 
led = LED(17)
button = Button(18)

picam = Picamera2()

print("Press the button to toggle the LED. Press Ctrl+C to exit.")

def startup(led, button):
    if led is None:
        led = LED(17)
    if button is None:
        button = Button(18)
    #if resetButton is None:
        #resetButton = Button(23)


def blinking():
    for i in range(5):
        led.on()
        sleep(0.1)
        led.off()
        sleep(0.2)

def RecordingState(method: str = "canny",
                  show: bool = False,
                   model_path: str ="model.yml.gz"):
    led.on()
    sleep(0.5)
    height = 480
    width = 640
    picam.configure(picam.create_preview_configuration(main={'format': "RGB888",'size': (width, height)}))
    picam.start()
    
    print("starting cam")
    timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    today = datetime.datetime.now().strftime("%Y-%m-%d")
    outfile = f"./OutVideos/{today}/{method}/{timestamp}.mp4"
    os.makedirs(f"./OutVideos/{today}/{method}/", exist_ok=True)
    
    # Optional model for structured edges
    sed = None
    if method == "structured":
        if model_path is None:
            raise ValueError("Structured edge detector needs --model path to model.yml.gz")
        if not Path(model_path).exists():
            raise FileNotFoundError(f"Model file not found: {model_path}")
        sed = cv.ximgproc.createStructuredEdgeDetection(str(model_path))
    
    
    #print(picam.capture_metadata()) #useful possibly for color correction
    
    #fps = int(cap.get(cv.CAP_PROP_FPS)) or 60
    fps = 30
    
    fourcc = cv.VideoWriter_fourcc(*'mp4v')
    out = None
    #out = cv.VideoWriter(outfile, fourcc, fps, (width, height), isColor=True)
    #edge_out = cv.VideoWriter(canny_outfile, fourcc, fps, (width, height), isColor=False)
    while True:
        frame = picam.capture_array()
        if not frame.any():
            break

        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        blur = cv.GaussianBlur(gray, (5, 5), 0)

        if method == "canny":
            edges = cv.Canny(blur, 50, 150)
        elif method == "sobel":
            grad_x = cv.Sobel(blur, cv.CV_16S, 1, 0, ksize=3)
            grad_y = cv.Sobel(blur, cv.CV_16S, 0, 1, ksize=3)
            absx = cv.convertScaleAbs(grad_x)
            absy = cv.convertScaleAbs(grad_y)
            edges = cv.addWeighted(absx, 0.5, absy, 0.5, 0)
        elif method == "structured":
            # structured edge expects float RGB in [0,1]
            rgb_float = cv.cvtColor(frame, cv.COLOR_BGR2RGB) / 255.0
            edges_float = sed.detectEdges(np.float32(rgb_float))
            edges = (edges_float * 255).astype(np.uint8)
        else:
            raise ValueError(f"Unknown method: {method}")

        # Stack original + edges for easy inspection
        edges_bgr = cv.cvtColor(edges, cv.COLOR_GRAY2BGR)
        combined = np.hstack((frame, edges_bgr))

        if out is None:
            h, w = combined.shape[:2]
            out = cv.VideoWriter(outfile, fourcc, fps, (w, h))

        out.write(combined)

        if show:
            cv.imshow("Edges", combined)
            #cv.imshow("Live Cam feed", frame)
            if cv.waitKey(1) & button.is_pressed:
                break
        if not show:
            if button.is_pressed:
                break

    if out:
        out.release()
    if show:
        cv.destroyAllWindows()
    led.off()
    sleep(0.5)
    picam.stop_recording()

blinking()
def main():
    while True:
        #if resetButton.is_pressed:
         #   led.close()
          #  button.close()
           # resetButton.close()
            #exit()
        if button.is_pressed:  # Check if the button is pressed
            #startup(led, button)
            RecordingState(method='canny', show=False, model_path="model.yml.gz")
if __name__ == "__main__":
    main()
