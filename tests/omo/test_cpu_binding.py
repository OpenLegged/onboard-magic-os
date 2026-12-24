"""Every ORT session runs on bound buffers (``botlab._runtime._processors._ort_binding``):
the same results as plain ONNX Runtime, feeds of the wrong shape refused, and concurrent
bindings of one session independent."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest
from botlab._runtime._processors._ort_binding import _dtype, bound_session, configure_cpu_options

ort = pytest.importorskip("onnxruntime")
CPU = "CPUExecutionProvider"
IDENTITY = Path(__file__).parents[1] / "assets" / "identity.onnx"


def _session(content):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    configure_cpu_options(options)
    return ort.InferenceSession(content, sess_options=options, providers=[CPU])


def _two_inputs(shape=(1, 3), dtype=1, *, passthrough=False):
    onnx = pytest.importorskip("onnx")
    helper = onnx.helper

    def port(name, dim=shape):
        return helper.make_tensor_value_info(name, dtype, dim)

    graph = helper.make_graph(
        [helper.make_node("Add", ["left", "right"], ["sum"]),
         helper.make_node("Sub", ["left", "right"], ["diff"])],
        "arithmetic",
        [port("left"), port("right")],
        [port("sum"), port("diff")] + ([port("left")] if passthrough else []),
    )
    return _session(helper.make_model(
        graph, ir_version=8, opset_imports=[helper.make_opsetid("", 17)],
    ).SerializeToString())


def test_cpu_scheduling_preserves_intra_op_thread_setting():
    options = ort.SessionOptions()
    options.intra_op_num_threads = 3
    configure_cpu_options(options)
    assert options.intra_op_num_threads == 3
    assert options.inter_op_num_threads == 1
    assert options.execution_mode == ort.ExecutionMode.ORT_SEQUENTIAL
    for pool in ("intra_op", "inter_op"):
        assert options.get_session_config_entry(f"session.{pool}.allow_spinning") == "0"


def _feeds(session, left, right):
    bound = session.bind({"left": left.shape, "right": right.shape})
    bound.inputs["left"][...] = left
    bound.inputs["right"][...] = right
    return bound


def test_bound_results_match_plain_run_for_every_output():
    session = bound_session(_two_inputs())
    rng = np.random.default_rng(1)
    for _ in range(20):
        left, right = rng.normal(size=(1, 3)).astype(np.float32), rng.normal(size=(1, 3)).astype(np.float32)
        bound = _feeds(session, left, right)
        bound.run()
        for name, expected in zip(("sum", "diff"), session.run(["sum", "diff"], {"left": left, "right": right})):
            np.testing.assert_array_equal(bound.outputs[name], expected)


def test_feeds_of_another_shape_cannot_be_written():
    session = bound_session(_two_inputs())
    bound = session.bind({"left": (1, 3), "right": (1, 3)})
    for invalid in (np.zeros((3, 1), np.float32), np.zeros(4, np.float32)):
        with pytest.raises(ValueError):
            bound.inputs["left"][...] = invalid
    np.testing.assert_array_equal(bound.inputs["left"], np.zeros((1, 3), np.float32))
    with pytest.raises(ValueError, match="no static shape"):
        session.bind({"left": ("batch", 3), "right": (1, 3)})


def test_every_session_binds_and_unsupported_types_are_refused_by_name():
    dynamic = bound_session(_two_inputs(shape=("batch", 3))).bind({"left": (1, 3), "right": (1, 3)})
    assert dynamic.outputs["sum"].shape == (1, 3)
    integer = bound_session(_two_inputs(dtype=7)).bind({"left": (1, 3), "right": (1, 3)})
    assert integer.outputs["sum"].dtype == np.int64
    # An output that is an input under another name is that input's buffer.
    alias = bound_session(_two_inputs(passthrough=True)).bind({"left": (1, 3), "right": (1, 3)})
    assert alias.outputs["left"] is alias.inputs["left"]

    class Port:
        name, type = "y", "tensor(bfloat16)"

    with pytest.raises(ValueError, match="bfloat16"):
        _dtype(Port())


def test_shared_cpu_session_keeps_concurrent_bindings_independent():
    session = bound_session(_session(IDENTITY))

    def compute(value):
        bound = session.bind({"obs": (1, 1)})
        bound.inputs["obs"][...] = value
        bound.run()
        return bound.outputs["action"].item()

    with ThreadPoolExecutor(max_workers=4) as threads:
        assert list(threads.map(compute, range(80))) == list(range(80))
