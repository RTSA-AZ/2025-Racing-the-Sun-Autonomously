import onnx
# Exports just the flattened ONNX graph without SequenceConstruct nodes (probably just the segmentation)
ONNX_FILE = "yolopv2.onnx"
print("Loading ONNX graph for surgery...")
model = onnx.load(ONNX_FILE)

# 1. Remove the 'pred' Sequence output
new_outputs = [out for out in model.graph.output if out.name != "pred"]
del model.graph.output[:]
model.graph.output.extend(new_outputs)

# 2. Remove the SequenceConstruct node
new_nodes = [node for node in model.graph.node if node.op_type != "SequenceConstruct"]
del model.graph.node[:]
model.graph.node.extend(new_nodes)

onnx.save(model, ONNX_FILE)
print("Successfully severed SequenceConstruct! TensorRT will now accept the graph.")
