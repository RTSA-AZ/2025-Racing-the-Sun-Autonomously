#!/usr/bin/env python3
"""
Look inside yolo26s-sem.engine BEFORE driving.
  ~/yolo-env/bin/python inspect_engine.py [engine] [picture.jpg]
Prints every engine input/output, runs one picture, prints the share of each class
and saves inspect_overlay.png (colored class map) so you can check that the road is "road".
"""
import sys, os, time
import numpy as np, cv2, torch, tensorrt as trt

ENGINE = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/ros2_ws/models/yolo26s-sem.engine')
PIC = sys.argv[2] if len(sys.argv) > 2 else None
NAMES = ['road', 'sidewalk', 'building', 'wall', 'fence', 'pole', 'traffic light', 'traffic sign',
         'vegetation', 'terrain', 'sky', 'person', 'rider', 'car', 'truck', 'bus', 'train',
         'motorcycle', 'bicycle']

import json
with open(ENGINE, 'rb') as f:                      # Ultralytics engines start with a text header
    n = int.from_bytes(f.read(4), 'little')
    meta = None
    if 0 < n < 1_000_000:
        try:
            meta = json.loads(f.read(n).decode('utf-8'))
        except Exception:
            meta = None
    if not isinstance(meta, dict):
        meta = None
        f.seek(0)
    blob = f.read()
if meta:
    print('Ultralytics engine. task =', meta.get('task'), ' imgsz =', meta.get('imgsz'))
    nm = meta.get('names')
    if isinstance(nm, dict):
        NAMES = [nm[k] for k in sorted(nm, key=lambda k: int(k))]
    print('classes:', NAMES)
else:
    print('plain TensorRT engine (no header), using the Cityscapes class names')

log = trt.Logger(trt.Logger.ERROR)
rt = trt.Runtime(log)
eng = rt.deserialize_cuda_engine(blob)
if eng is None:
    sys.exit('TensorRT could not load the engine (built on another device / TensorRT version?)')
ctx = eng.create_execution_context()
tnames = [eng.get_tensor_name(i) for i in range(eng.num_io_tensors)]
for n in tnames:
    if eng.get_tensor_mode(n) == trt.TensorIOMode.INPUT and any(int(v) <= 0 for v in eng.get_tensor_shape(n)):
        ctx.set_input_shape(n, (1, 3, 640, 640))
ins, outs = {}, {}
for n in tnames:
    shp = tuple(int(v) for v in ctx.get_tensor_shape(n))
    dt = trt.nptype(eng.get_tensor_dtype(n))
    t = torch.empty(shp, dtype=torch.from_numpy(np.empty(0, dtype=dt)).dtype, device='cuda')
    ctx.set_tensor_address(n, t.data_ptr())
    isin = eng.get_tensor_mode(n) == trt.TensorIOMode.INPUT
    (ins if isin else outs)[n] = t
    print(('INPUT ' if isin else 'OUTPUT'), n, shp, np.dtype(dt).name)

name_in = next(iter(ins)); H, W = ins[name_in].shape[2:]
img = cv2.imread(PIC) if PIC else np.full((640, 640, 3), 128, np.uint8)
if img is None: sys.exit(f'cannot read {PIC}')
img = cv2.resize(img, (640, 640))
s = min(W / 640, H / 640); nw, nh = int(round(640 * s)), int(round(640 * s))
canvas = np.full((H, W, 3), 114, np.uint8)
pt, pl = (H - nh) // 2, (W - nw) // 2
canvas[pt:pt + nh, pl:pl + nw] = cv2.resize(img, (nw, nh))
inp = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32) / 255.0
ins[name_in].copy_(torch.from_numpy(inp.astype(np.dtype(ins[name_in].cpu().numpy().dtype))).unsqueeze(0))
st = torch.cuda.Stream()
for k in range(6):
    t0 = time.time()
    ctx.execute_async_v3(stream_handle=st.cuda_stream); st.synchronize()
    ms = (time.time() - t0) * 1000
print(f'engine time (last of 6 runs): {ms:.1f} ms  -> about {1000 / ms:.0f} FPS before post-processing')

for n, t in outs.items():
    a = t.cpu().numpy()
    print(f"output '{n}' shape={a.shape} min={a.min():.3f} max={a.max():.3f}")
big = max(outs.values(), key=lambda t: t.numel()).cpu().numpy()
sq = np.squeeze(big)
if sq.ndim == 3:
    cls = sq.argmax(0) if sq.shape[0] <= 128 else sq.argmax(-1)
else:
    cls = sq.astype(np.int64)
cls = cls.astype(np.uint8)
share = np.bincount(cls.ravel(), minlength=256)[:len(NAMES)] / cls.size
if H != 640 or W != 640:
    print(f'NOTE: engine input is {W}x{H}, the camera gives 640x640. It works, but a 640x640 engine avoids a resize.')
print('class share of the whole picture:')
for i in np.argsort(share)[::-1]:
    if share[i] > 0.002: print(f'  {i:2d} {NAMES[i]:14s} {100 * share[i]:5.1f}%')
rng = np.random.RandomState(3); pal = rng.randint(40, 255, (256, 3)).astype(np.uint8); pal[0] = (255, 160, 0)
col = cv2.resize(pal[cls], (W, H), interpolation=cv2.INTER_NEAREST)
cv2.imwrite('inspect_overlay.png', cv2.addWeighted(canvas, 0.5, col, 0.5, 0))
print('saved inspect_overlay.png  (cyan-orange = class 0 = road)')
