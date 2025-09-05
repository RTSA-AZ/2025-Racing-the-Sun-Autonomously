import argparse, json, csv
import numpy as np
import matplotlib.pyplot as plt

ap = argparse.ArgumentParser()
ap.add_argument('--gps_csv', required=True)       # from rts_gps export
ap.add_argument('--centerline_csv', required=True) # export your centerline as x,y pixels
args = ap.parse_args()

def load_csv(path):
    arr=[]
    with open(path) as f:
        next(f)
        for line in f:
            x,y=line.strip().split(','); arr.append([float(x),float(y)])
    return np.array(arr)

gps = load_csv(args.gps_csv)
cen = load_csv(args.centerline_csv)

# crude normalization for overlay (scale + translate)
cen_norm = cen - cen.mean(0)
gps_norm = gps - gps.mean(0)
s = (np.linalg.norm(gps_norm, axis=1).ptp() / np.linalg.norm(cen_norm, axis=1).ptp())
cen_norm *= s

plt.figure()
plt.plot(gps_norm[:,0], gps_norm[:,1], label='GPS', linewidth=2)
plt.plot(cen_norm[:,0], cen_norm[:,1], label='Video Centerline')
plt.axis('equal'); plt.legend(); plt.title('Video vs GPS (normalized)')
plt.show()

