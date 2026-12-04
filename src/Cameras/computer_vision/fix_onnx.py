import onnx
from onnx import shape_inference, utils
import onnxruntime as ort, numpy as np

src = "/workspace/rover/src/Cameras/video_streaming/config/hammer/hammer.onnx"
dst = "/workspace/rover/src/Cameras/computer_vision/config/hammer.onnx"  # new file; the original is untouched

m = shape_inference.infer_shapes(onnx.load(src))

inp = m.graph.input[0]
print("input:", inp.name, [d.dim_value for d in inp.type.tensor_type.shape.dim])

# Find tensors with the raw detection-head layout
candidates = []
for vi in m.graph.value_info:
    dims = [d.dim_value for d in vi.type.tensor_type.shape.dim]
    if dims in ([1, 5, 8400], [1, 8400, 5]):
        candidates.append((vi.name, dims))
print("candidates:", candidates)

utils.extract_model(
    src, dst, input_names=["input"], output_names=["/0/model.22/Concat_7_output_0"]
)
print("\n\ndone")

s = ort.InferenceSession(dst)
print("\n\n")
print(s.get_inputs()[0].name, s.get_inputs()[0].shape)
x = np.random.rand(1, 3, 640, 640).astype(np.float32)
out = s.run(None, {s.get_inputs()[0].name: x})[0]
print(s.get_outputs()[0].name, out.shape)
print("box rows min/max:", out[0, :4].min(), out[0, :4].max())
print("score row min/max:", out[0, 4].min(), out[0, 4].max())
