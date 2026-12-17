"""The optional arithmetic kernels must preserve NumPy's Float32Array results."""

import numpy as np
import pytest
from botlab._runtime._processors import _math, _temporal

from omo._kernel import native as _native


@pytest.fixture
def native():
    if _native is None:
        pytest.skip("build the optional OMO extension to test numeric kernels")
    return _native


def test_affine_rounding_and_exceptional_lanes(native):
    a, b = 1 + 2**-23, -(1 + 2**-22)
    x = np.array([a, -1, 0, -0.0, 3], np.float32)
    x.flags.writeable = False
    y = np.empty_like(x)
    assert native.affine(x[:1], a, b, y[:1])
    assert y[0] == 2**-46
    scale, bias = np.full(x.size, a), np.full(x.size, b)
    assert native.affine(x, scale, bias, y)
    assert y.tobytes() == (x * scale + bias).astype(np.float32).tobytes()

    # Even an exceptional last element must fall back before writing earlier lanes.
    scale[-1] = float(np.finfo(np.float32).max)
    y.fill(17)
    assert not native.affine(x, scale, bias, y)
    assert np.all(y == 17)
    proc = _math.MathProcessor()
    proc.init({"operation": "affine", "scale": scale, "offset": bias}, [x.size])
    with np.errstate(over="raise"), pytest.raises(FloatingPointError):
        proc.compute([x])


@pytest.mark.parametrize("operation", ["add", "subtract", "multiply", "divide"])
def test_vector_rounding_and_broadcast_in_either_direction(native, operation):
    x = np.linspace(-4, 4, 23, dtype=np.float32)
    y = np.linspace(1, 5, 23, dtype=np.float32)
    for a, b in ((x, y), (x[:1], y), (x, y[:1])):
        out = np.empty_like(x)
        assert native.vector_math(operation, a, b, out)
        expected = getattr(np, operation)(a.astype(np.float64), b.astype(np.float64))
        assert out.tobytes() == expected.astype(np.float32).tobytes()


def test_fallback_preserves_divide_by_zero_and_subnormal_results(native):
    x = np.array([1, 0, -1, np.finfo(np.float32).tiny], np.float32)
    y = np.array([0, 0, -0.0, 2], np.float32)
    proc = _math.VectorMathProcessor()
    proc.init({"operation": "divide"}, [4, 4])
    with np.errstate(divide="raise", invalid="raise"):
        proc.compute([x, y])
    out = proc.output_buffers[0]
    assert np.isposinf(out[0]) and np.isnan(out[1]) and np.isposinf(out[2])
    assert out[3] == float(x[3]) / 2
    assert not native.vector_math("divide", x[3:], y[3:], out[:1])


def test_clamp_preserves_zero_and_first_failure_without_partial_writes(native):
    x = np.resize(np.array([-20, 20, -0.0, 0.0], np.float32), 640)
    lo, hi = np.full_like(x, -18), np.full_like(x, 18)
    out = np.empty_like(x)
    assert native.clamp(x, lo, hi, out)
    assert out.tobytes() == np.clip(x, lo, hi).tobytes()
    x[-2:] = [np.inf, np.nan]
    proc = _math.ClampProcessor()
    proc.init({"min": -18, "max": 18}, [640])
    with pytest.raises(ValueError, match=r"input\[638\] is not finite"):
        proc.compute([x])
    assert not proc.output_buffers[0].any()


def test_no_writes_through_invalid_or_overlapping_buffers(native):
    x = np.array([1, 2, 3, 4], np.float32)
    unaligned = np.frombuffer(bytearray(13), dtype=np.float32, offset=1)
    readonly = x[:3].copy()
    readonly.flags.writeable = False
    for bad in (None, b"abc", x, x[:2], x[:3].reshape(3, 1), x[:3][::-1],
                x[:3].view(np.int32), x[:3].astype(">f4"), unaligned):
        dst = np.full_like(x[:3], 13)
        assert not native.clamp(bad, -x[:3], x[:3], dst)
        assert not native.affine(bad, np.ones(3), np.zeros(3), dst)
        assert not native.vector_math("add", bad, x[:3], dst)
        assert np.all(dst == 13)
    for out in (x[1:], readonly, unaligned, x[:3].astype(np.float64)):
        assert not native.affine(x[:3], np.ones(3), np.zeros(3), out)
        assert not native.vector_math("multiply", x[:3], x[:3], out)
        assert not native.clamp(x[:3], -x[:3], x[:3], out)
    assert not native.affine(x, np.ones(3), np.zeros(4), np.empty_like(x))
    assert not native.clamp(x, -x, x[:2], np.empty_like(x))
    assert not native.vector_math("unknown", x, x, np.empty_like(x))
    assert not native.vector_math("add", x[:1], x[:1], np.empty_like(x))
    np.testing.assert_array_equal(x, [1, 2, 3, 4])


def test_masked_array_keeps_its_python_semantics():
    x = np.ma.array([3, 4, 5], dtype=np.float32, mask=[True, False, False])
    proc = _math.MathProcessor()
    proc.init({"operation": "multiply", "value": 2}, [3])
    proc.compute([x])
    expected = np.empty(3, dtype=np.float32)
    expected[:] = x * np.full(3, 2.0) + np.zeros(3)
    np.testing.assert_array_equal(proc.output_buffers[0], expected)


def test_whole_ring_history_matches_explicit_offsets_across_resets():
    whole, gather = _temporal.HistoryProcessor(), _temporal.HistoryProcessor()
    config = {"stackSize": 10, "sampleDecimation": 2, "initialFillValue": -1}
    whole.init(config, [72])
    gather.init(dict(config, sampleOffsets=list(range(-10, 0))), [72])
    output = whole.output_buffers[0]
    for _ in range(2):
        for step in range(45):
            src = np.arange(72, dtype=np.float32) + step
            whole.compute([src])
            gather.compute([src])
            assert output is whole.output_buffers[0]
            assert output.tobytes() == gather.output_buffers[0].tobytes()
        whole.reset()
        gather.reset()
