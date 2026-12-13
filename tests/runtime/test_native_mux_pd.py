"""Native kernels must either match the processor or leave output untouched."""

import numpy as np
import pytest

from botlab._runtime._processors import _parts, _pd
from omo._kernel import native

pytestmark = pytest.mark.skipif(native is None, reason="optional extension not built")


def test_mux_copies_all_float_bits_and_preserves_input_order():
    source = np.array([np.nan, -0., np.inf, -np.inf, 1.25, 3.5], np.float32)
    source.flags.writeable = False
    inputs = [source[2:], source[:2], source[2:3]]
    out = np.empty(7, np.float32)
    assert native.mux(inputs, [0, 4, 6], out)
    assert out.tobytes() == np.concatenate(inputs).tobytes()


def test_mux_rejects_bad_last_segment_before_writing_anything():
    x = np.arange(4, dtype=np.float32)
    out = np.full(4, 9, np.float32)
    for value in (None, x[::2], x, x[:1], x[:2].astype(np.float64), out[:2]):
        assert not native.mux([x[:2], value], [0, 2], out)
    for offsets in ([0], [0, -1], [0, 10**99], [0, 3]):
        assert not native.mux([x[:2], x[2:]], offsets, out)
    out.flags.writeable = False
    assert not native.mux([x], [0], out)
    assert np.all(out == 9)

    mux = _parts.MuxProcessor()
    mux.init({"channels": 2}, [2, 2])
    dst = mux.output_buffers[0]
    mux.compute([x[2:], dst[:2]])  # The second slice sees the first write.
    assert dst.tolist() == [2., 3., 2., 3.]
    with pytest.raises(ValueError, match="Missing input at slot 1"):
        mux.compute([x[:2], None])
    assert dst.tolist() == [0., 1., 2., 3.]


def test_pd_rounds_only_after_binary64_math_and_asymmetric_clip():
    x = 1 + 2**-23
    target = np.array([x, 1., 7., -8., -0.], np.float32)
    qpos = np.array([0., 2**-25, -3., 2., 0.], np.float32)
    qvel = np.array([1 + 2**-22, 1., 2., -1., 0.], np.float32)
    kp = np.array([x, 1., 4., 2., 1.])
    kd = np.ones(5)
    lo, hi = np.full(5, -4.), np.full(5, 2.)
    out = np.empty_like(target)
    assert native.position_pd(target, qpos, qvel, kp, kd, lo, hi, out)
    assert out.tobytes() == np.array([2**-46, -(2**-25), 2., -4., -0.], np.float32).tobytes()


def test_pd_last_lane_errors_fall_back_before_clip_or_write():
    target = np.array([2., -1., 3.], np.float32)
    x = np.zeros_like(target)
    kp = np.ones(3)
    out = np.full(3, 99, np.float32)
    processor = _pd._PDController()
    processor.init({"kps": kp, "kds": kp, "effortLimit": [1.]}, 3, "test")
    for value in (np.nan, np.inf, -np.inf):
        target[-1] = value
        assert not native.position_pd(target, x, x, kp, kp, -kp, kp, out)
        with pytest.raises(ValueError, match=r"computed tau\[2\] is not finite"):
            processor.compute(target, x, x, out)
    target[-1] = 3.
    for bad in (x[::2], x.astype(np.float64), np.zeros(6, np.float32)[::2], out):
        assert not native.position_pd(target, x, bad, kp, kp, -kp, kp, out)
    assert np.all(out == 99)
    processor.update_gains(kps=[.25, 0., 2.])
    processor.compute(target, x, x, out)
    assert out.tolist() == [.5, 0., 1.]
