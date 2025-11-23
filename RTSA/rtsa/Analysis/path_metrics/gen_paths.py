import pandas as pd
cl = pd.read_csv("..\\..\\Software\\vision\\roi_centerline\\sample_outputs\\centerline.csv")
a = cl.groupby("y_px")["x_px"].mean().reset_index()
a["x"] = (a["x_px"]*0.02)
a["y"] = (a["y_px"]*0.02)
a[["x","y"]].to_csv("actual.csv", index=False)
exp = a.copy(); exp["x"] = exp["x"] + 0.5
exp[["x","y"]].to_csv("expected.csv", index=False)
print("Wrote expected.csv and actual.csv")
