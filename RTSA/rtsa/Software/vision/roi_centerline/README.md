# ROI Tuner GUI Controls

This GUI is used for interactively tuning road/lane detection. Below are the descriptions of each trackbar (slider):

### ROI (yellow polygon defining the search area)

- **TL_x% / TL_y%** – top-left corner of ROI polygon (percent of frame width/height).
- **TR_x% / TR_y%** – top-right corner of ROI polygon.
- **BR_x% / BR_y%** – bottom-right corner.
- **BL_x% / BL_y%** – bottom-left corner.  
  → The ROI constrains detection to a trapezoid covering the visible road.

### Edge detection

- **method (0=c,1=s)** – edge detection method. `0=Canny` (recommended), `1=Sobel`.
- **canny_low / canny_high** – thresholds for Canny edge detection. Lower = more edges (noisier); higher = fewer edges (cleaner).
- **blur_idx(0..N)** – how much Gaussian blur to apply before edge detection. Larger = smoother edges but may lose fine details.
- **dilate_iters** – how many times to dilate (thicken) detected edges. Useful to connect broken edges.

### Raw lane extraction

- **raw_y_step** – vertical spacing between sampled rows. Smaller = denser sampling but slower.
- **raw_min_gap** – minimum pixel gap between left and right lane boundaries for that row to count as valid.
- **arrow_hop** – spacing between direction arrows drawn along the centerline.

### Seeded road mask

- **use_seed_mask (0/1)** – whether to enable bottom-centered flood-fill mask. When ON, only road interior edges are kept.
- **mask_close** – morphological “close” iterations to seal gaps in the inverse edge map before flood fill.
- **mask_expand** – dilates the filled mask outward so that boundary edges are included.
- **seed_y_off** – how far above the bottom of the frame to place the flood-fill seed point.

### Centerline smoothing

- **center_med_win** – median filter window size for x-values along the centerline. Larger = smoother but less responsive.
- **center_jump_px** – maximum allowed pixel jump between adjacent rows of the centerline. Filters out spikes/outliers.
