"""One-time TorchScript migration, then torch.export-based ONNX export.

Requires torch, onnx, onnxscript. TS2EPConverter is a private PyTorch API.
Python 3.12 is preferable for the initial TorchScript conversion.
"""
from pathlib import Path

import onnx
import torch

ROOT = Path(__file__).resolve().parent
EXPORTED = ROOT / "yolopv2.pt2"
ONNX_OUT = ROOT / "yolopv2_modern.onnx"

def flatten_outputs(item):
    if isinstance(item, (list, tuple)):
        return tuple(t for child in item for t in flatten_outputs(child))
    if not isinstance(item, torch.Tensor):
        raise TypeError(f"Expected tensor, got {type(item)}")
    return (item,)

class FlattenWrapper(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, x):
        return flatten_outputs(self.model(x))


def main():
    sample = torch.randn(1, 3, 640, 640)
    if EXPORTED.exists():
        program = torch.export.load(EXPORTED)
    else:
        from torch._export.converter import TS2EPConverter

        print("Converting TorchScript to ExportedProgram...", flush=True)
        source = torch.jit.load(str(ROOT / "yolopv2.pt"), map_location="cpu").eval()
        converted = TS2EPConverter(source, (sample,)).convert()
        
        # Wrap the converted module, never the original ScriptModule.
        program = torch.export.export(
            FlattenWrapper(converted.module()), (sample,), strict=False
        )

        with torch.no_grad():
            expected = flatten_outputs(source(sample))
            actual = flatten_outputs(program.module()(sample))
        if len(expected) != len(actual):
            raise RuntimeError("Migration changed the output count")
        
        for reference, result in zip(expected, actual):
            torch.testing.assert_close(result, reference, rtol=1e-4, atol=1e-5)

        torch.export.save(program, EXPORTED)
        print(f"Validated and saved {EXPORTED}", flush=True)

    with torch.no_grad():
        outputs = flatten_outputs(program.module()(sample))

    torch.onnx.export(
        program, (sample,), str(ONNX_OUT), dynamo=True, opset_version=18,
        verbose=False,  # Avoid Unicode progress symbols on Windows consoles.
        input_names=["input"],
        output_names=[f"output_{i}" for i in range(len(outputs))],
    )

    graph = onnx.load(str(ONNX_OUT))
    onnx.checker.check_model(graph)

    for output in graph.graph.output:
        if not output.type.HasField("tensor_type"):
            raise RuntimeError(f"Non-tensor output: {output.name}")
        print(output.name, output.type)

    print(f"Wrote and validated {ONNX_OUT}")


if __name__ == "__main__":
    main()
