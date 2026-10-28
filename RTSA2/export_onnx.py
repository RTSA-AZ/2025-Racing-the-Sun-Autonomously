import torch

print("Loading YOLOP model...")
model = torch.hub.load('hustvl/yolop', 'yolop', pretrained=True)
model.eval()

# Create a dummy image matching our ROS2 processing resolution
dummy_input = torch.randn(1, 3, 640, 640)

print("Tracing and exporting to ONNX...")
torch.onnx.export(
    model, 
    dummy_input, 
    "yolop.onnx", 
    opset_version=12, 
    input_names=['input'], 
    output_names=['det_out', 'drive_area_seg', 'lane_line_seg']
)
print("Successfully exported yolop.onnx!")
