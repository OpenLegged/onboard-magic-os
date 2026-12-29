"""Run with python -I -B. No robot APIs. Optional Go2 Velocity model in cwd."""
import base64
import importlib.metadata
import resource
import sys
import time
from pathlib import Path

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
mode = sys.argv[1]
if mode in ("patched", "official"):
    sys.path.insert(0, str(Path(mode).resolve()))

import numpy as np  # noqa: E402
import onnxruntime as ort  # noqa: E402

expected = {"patched": "1.19.2+omo.1", "official": "1.19.2", "installed": "1.19.2+omo.1",
            "baseline": "1.18.1"}[mode]
assert importlib.metadata.version("onnxruntime") == expected
if mode in ("patched", "official"):
    assert Path(mode).resolve() in Path(ort.__file__).resolve().parents
print(expected, ort.__version__, ort.__file__, np.__version__, flush=True)
opts = ort.SessionOptions()
opts.intra_op_num_threads = opts.inter_op_num_threads = 1
cpu = ["CPUExecutionProvider"]
model = base64.b64decode("CAc6NwoOCgF4CgF4EgF5IgNBZGQSA29tb1oPCgF4EgoKCAgBEgQKAggCYg8KAXkSCgoICAESBAoCCAJCBAoAEA0=")
add = ort.InferenceSession(model, opts, providers=cpu)
x = np.array([1.5, -2], dtype=np.float32)
np.testing.assert_array_equal(add.run(None, {"x": x})[0], x + x)
print("Add OK", flush=True)
if mode == "installed" and not Path("policy.onnx").exists():
    sys.exit(0)
session = ort.InferenceSession("policy.onnx", opts, providers=cpu)
arg, = session.get_inputs()
assert arg.shape == [1, 47]
rng = np.random.default_rng(1234)
inputs = [{arg.name: np.zeros((1, 47), dtype=np.float32)}]
inputs.extend({arg.name: rng.normal(size=(1, 47)).astype(np.float32)} for _ in range(99))
for sample in inputs[:20]:
    session.run(None, sample)
out, times = [], []
for sample in inputs:
    start = time.perf_counter_ns()
    result, = session.run(None, sample)
    times.append((time.perf_counter_ns() - start) / 1000)
    out.append(result)
out = np.stack(out)
assert out.shape == (100, 1, 12) and np.isfinite(out).all()
if mode == "baseline":
    np.save("baseline.npy", out)
else:
    ref = np.load("baseline.npy", allow_pickle=False)
    print("max abs diff", np.max(np.abs(out - ref)))
    np.testing.assert_allclose(out, ref, rtol=1e-4, atol=1e-5)
print("100 OK, median/p95 us", np.percentile(times, [50, 95]))
if len(sys.argv) > 2:
    np.save(sys.argv[2], times)
