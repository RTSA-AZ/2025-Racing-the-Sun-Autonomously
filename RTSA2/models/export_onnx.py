import onnx
import torch

WEIGHTS = "yolopv2.pt"
ONNX_OUT = "yolopv2.onnx"

print(f"Loading {WEIGHTS} (TorchScript, CAIC-AD YOLOPv2) ...")
base_model = torch.jit.load(WEIGHTS, map_location="cpu")
base_model.eval()

# Intercept and flatten the PyTorch outputs to prevent ONNX SequenceConstructs
class FlattenWrapper(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model
        
    def forward(self, x):
        outputs = self.model(x)
        flat_outputs = []
        def flatten(item):
            if isinstance(item, (list, tuple)):
                for i in item:
                    flatten(i)
            else:
                flat_outputs.append(item)
        flatten(outputs)
        return tuple(flat_outputs)

model = FlattenWrapper(base_model)
model.eval()

dummy_input = torch.randn(1, 3, 640, 640)

print("Tracing and exporting flattened model to ONNX...")
torch.onnx.export(
    model,
    dummy_input,
    ONNX_OUT,
    opset_version=12,
    dynamo=False,
)
print(f"Wrote {ONNX_OUT}")

m = onnx.load(ONNX_OUT)
print("\nActual exported outputs:")
for o in m.graph.output:
    dims = [d.dim_value or d.dim_param for d in o.type.tensor_type.shape.dim]
    print(f"  {o.name:15s} {dims}")
