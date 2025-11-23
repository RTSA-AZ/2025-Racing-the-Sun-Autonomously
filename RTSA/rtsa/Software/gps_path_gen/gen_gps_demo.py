import pandas as pd, numpy as np
from pathlib import Path

if __name__ == "__main__":
    t=np.arange(0,100)
    lat0, lon0 = 32.107, -110.793
    lat = lat0 + 1e-4*np.r_[np.linspace(0,1,25), np.ones(25), np.linspace(1,0,25), np.zeros(25)]
    lon = lon0 + 1e-4*np.r_[np.zeros(25), np.linspace(0,1,25), np.ones(25), np.linspace(1,0,25)]
    Path('.').mkdir(parents=True, exist_ok=True)
    pd.DataFrame({"time":t,"lat":lat,"lon":lon}).to_csv("gps_demo.csv", index=False)
    print('wrote gps_demo.csv')

