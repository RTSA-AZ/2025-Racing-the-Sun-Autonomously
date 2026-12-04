# ROS2

## Structure




## YoloPV2

YoloPV2 is the primary model used within the Jetson Orin Nano utilized by RTSA2. This model is responsible for road segmentation in conjunction with the `centerline` algorithm, responsible for a large part of automated steering (not including object detection). The Jetson cannot process the entire YoloPV2 model at a high level of processing, so the model is flattenned to only include the transformations necessary to segmentation.

### Model Generation/Setup

This section details the methods used to generate the flatenned model. 

#### Prerequisites

Before beginning, ensure that your environment has a version [Python](https://www.python.org/downloads/) >= 3.12 by running:
```shell
py --version
```
After verifying an up-to-date Python version, install the `Pytorch`, `OpenCV` and `ONNX` python packages via:
```shell
pip install torch opencv-python onnx
# or
py -{version} pip install torch opencv-python onnx
```

#### Model Setup

1. Download the model from the [YOLOPv2 Github](https://github.com/CAIC-AD/YOLOPv2). This should be linked directly in the README, linked via the `trained model`.

2. 

