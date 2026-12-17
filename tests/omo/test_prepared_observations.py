"""Prepared web readers consume live, validated state and fresh transform settings."""

from dataclasses import replace
from functools import wraps

import numpy as np
import pytest

from omo._errors import AdapterError
from omo._kernel import native
from omo.contract import IDLE, InputStatus, RobotState
from omo.observations import Observations
from tests.omo.conftest import arm_xml

mujoco = pytest.importorskip("mujoco")


def binding(kind, dim, **config):
    from botlab.observations import ObservationProcessor

    processor = ObservationProcessor()
    processor.init({"dim": dim})
    return {"type": kind, "nodeId": kind, "data": dict(config, dim=dim), "processor": processor,
            "qposOffset": 7, "qvelOffset": 6}


@pytest.fixture
def scene():
    # A second free body ahead of the robot keeps qpos and qvel offsets distinct.
    xml = arm_xml(floating=True).replace(
        "<worldbody>", '<worldbody><body><freejoint/><geom size=".1"/></body>',
    )
    model = mujoco.MjModel.from_xml_string(xml)
    qpos = (*map(float, model.qpos0[:10]), 0.5, -0.5, 0.5, 0.5, 1.00000006, -0.125)
    state = RobotState("sim", 1, 0, 0.0, IDLE, (), (InputStatus("simulation", True),),
                       qpos=qpos, qvel=tuple(map(float, range(model.nv))))
    return model, state


def test_live_values_match_unprepared_sdk_for_scoped_robot(scene):
    model, state = scene
    nodes = [
        binding("obs-base-height", 1), binding("obs-base-ang-vel", 3, rootAngularVelocityFrame="body"),
        binding("obs-projected-gravity", 3), binding("obs-actions", 2),
        binding("obs-dof-pos", 2, indices=[1, 0, 1], scale=[2.1, -3.1], defaultAngles=[1.0, 0.2]),
        binding("obs-dof-vel", 2, indices=[0, 1], scale=0.05),
    ]
    reads = Observations(model, None, nodes, web=True)
    if native is not None:
        assert all(reads._readers)
    previous = np.array([0.2, -0.0], dtype=np.float32)
    data = reads.fill(state, previous, {}, simulation=True)
    assert not data.qpos.flags.writeable and not data.qvel.flags.writeable
    first = [node["processor"].output_buffers[0] for node in nodes]
    expected = [a.tobytes() for a in first]
    previous.fill(8)
    reads.fill(replace(state, qpos=(*state.qpos[:-1], 0.8)), previous, {}, simulation=True)
    assert expected == [a.tobytes() for a in first]
    assert reads.values()["obs-actions"] == [8, 8]
    reads._readers = ()
    reads.fill(state, np.array([0.2, -0.0], np.float32), {}, simulation=True)
    assert expected == [node["processor"].output_buffers[0].tobytes() for node in nodes]


def test_in_place_mapping_changes_and_invalid_samples_are_not_cached(scene):
    model, state = scene
    node = binding("obs-dof-pos", 2, indices=[0, 1], scale=[0.0, 1.0])
    reads = Observations(model, None, [node], web=True)
    reads.fill(state, None, {}, simulation=True)
    node["data"]["scale"][0] = -0.0
    reads.fill(state, None, {}, simulation=True)
    assert np.signbit(reads.values()["obs-dof-pos"][0])
    node["data"]["indices"][1] = 9
    with pytest.raises(ValueError, match="source index 9"):
        reads.fill(state, None, {}, simulation=True)
    with pytest.raises(AdapterError, match="non-finite simulation coordinates"):
        reads.fill(replace(state, qvel=(*state.qvel[:-1], float("nan"))), None, {}, simulation=True)


def test_web_sensor_precedes_root_and_bad_previous_action_still_fails(scene):
    model, state = scene
    nodes = [binding("obs-base-ang-vel", 3, imuSensors=True), binding("obs-actions", 2)]
    reads = Observations(model, None, nodes, web=True)
    raw = np.array([4, 5, 6], dtype="<f4").tobytes()
    state = replace(state, sensors={"obs-base-ang-vel": (raw,)})
    reads.fill(state, None, {}, simulation=True)
    assert reads.values() == {"obs-base-ang-vel": [4, 5, 6], "obs-actions": [0, 0]}
    with pytest.raises(ValueError, match="obs-actions must contain finite numbers"):
        reads.fill(state, np.array([1, 2, np.nan], np.float32), {}, simulation=True)


@pytest.mark.skipif(native is None, reason="optional extension not built")
def test_batch_reuses_only_released_outputs_and_matches_sdk(scene, monkeypatch):
    model, state = scene
    nodes = [
        binding("obs-base-height", 1), binding("obs-base-ang-vel", 3, rootAngularVelocityFrame="body"),
        binding("obs-projected-gravity", 3), dict(binding("obs-actions", 2), owner="arm"),
        binding("obs-dof-pos", 2, defaultAngles=[.125, -.125], scale=[1.05, -1.05]),
        binding("obs-dof-vel", 2, scale=.05),
    ]
    reads = Observations(model, None, nodes, web=True)
    calls = []
    original = native.fill_observations

    def track(*args):
        calls.append(original(*args))
        return calls[-1]

    monkeypatch.setattr(native, "fill_observations", track)
    rng = np.random.default_rng(10)
    for i in range(16):
        quat = rng.normal(size=4)
        quat /= np.linalg.norm(quat)
        current = replace(state, qpos=(*state.qpos[:10], *map(float, quat), *state.qpos[-2:]))
        previous = None if not i else rng.normal(size=2).astype(np.float32)
        reads.fill(current, previous, {}, simulation=True)
        expected = [b["processor"].output_buffers[0].tobytes() for b in nodes]
        saved, reads._readers = reads._readers, ()
        reads.fill(current, previous, {}, simulation=True)
        reads._readers = saved
        assert expected == [b["processor"].output_buffers[0].tobytes() for b in nodes]
    assert calls == [True] * 16

    # A trace can keep both generations live. Neither snapshot may be overwritten.
    held = []
    for i in range(3):
        reads.fill(state, np.full(2, i, np.float32), {}, simulation=True)
        held.append(nodes[3]["processor"].output_buffers[0])
    assert calls[-3:] == [True, True, False]
    assert [x.tolist() for x in held] == [[0., 0.], [1., 1.], [2., 2.]]


def test_group_actions_are_selected_by_owner_after_a_zero_initial_frame(scene):
    model, state = scene
    nodes = [dict(binding("obs-actions", 2), nodeId=name, owner=name) for name in ("left", "right")]
    reads = Observations(model, None, nodes, web=True)
    reads.fill(state, None, {}, simulation=True)
    assert reads.values() == {"left": [0., 0.], "right": [0., 0.]}

    actions = {"right": np.array([3., 4.], np.float32), "left": np.array([1., 2.], np.float32)}
    reads.fill(state, actions, {}, simulation=True)
    assert reads.values() == {"left": [1., 2.], "right": [3., 4.]}
    with pytest.raises(KeyError, match="right"):
        reads.fill(state, {"left": actions["left"]}, {}, simulation=True)


def test_batch_callback_fallback_preserves_order_and_validation(scene):
    model, state = scene
    a, b = binding("obs-dof-pos", 2), binding("obs-actions", 2)
    reads = Observations(model, None, [a, b], web=True)
    original = b["processor"].set_data
    seen = []

    def replace_action(values):
        seen.append(a["processor"].output_buffers[0].copy())
        original(values + 1.)

    b["processor"].set_data = replace_action
    reads.fill(state, np.array([2., -1.], np.float32), {}, simulation=True)
    assert reads.values()["obs-actions"] == [3., 0.]
    assert len(seen) == 1 and seen[0].tobytes() == np.array(state.qpos[-2:], np.float32).tobytes()
    del b["processor"].set_data
    with pytest.raises(ValueError, match="obs-actions must contain finite numbers"):
        reads.fill(state, np.array([0., np.inf], np.float32), {}, simulation=True)
    with np.errstate(over="raise"), pytest.raises(FloatingPointError):
        reads.fill(replace(state, qpos=(*state.qpos[:-1], 1e300)), None, {}, simulation=True)


@pytest.mark.parametrize("method", ["set_data", "set_output_data"])
def test_class_wrapper_installed_before_preparation_is_not_skipped(scene, monkeypatch, method):
    from botlab.observations import ObservationProcessor

    model, state = scene
    original = getattr(ObservationProcessor, method)

    @wraps(original)
    def wrapped(self, *args):
        original(self, *args[:-1], args[-1] + 1.)

    monkeypatch.setattr(ObservationProcessor, method, wrapped)
    reads = Observations(model, None, [binding("obs-actions", 2)], web=True)
    reads.fill(state, None, {}, simulation=True)
    assert reads.values()["obs-actions"] == [1., 1.]


def test_action_dtype_without_buffer_format_uses_sdk_conversion(scene):
    model, state = scene
    reads = Observations(model, None, [binding("obs-actions", 2)], web=True)
    reads.fill(state, np.ones(2, dtype="timedelta64[ns]"), {}, simulation=True)
    assert reads.values()["obs-actions"] == [1., 1.]


@pytest.mark.skipif(native is None, reason="optional extension not built")
def test_large_batch_keeps_native_dispatch(scene, monkeypatch):
    model, state = scene
    nodes = [dict(binding("obs-actions", 2), nodeId=str(i)) for i in range(97)]
    reads = Observations(model, None, nodes, web=True)
    calls = []
    original = native.fill_observations

    def track(*args):
        calls.append(original(*args))
        return calls[-1]

    monkeypatch.setattr(native, "fill_observations", track)
    reads.fill(state, np.array([2., -3.], np.float32), {}, simulation=True)
    assert calls == [True]
    assert reads.values() == {str(i): [2., -3.] for i in range(97)}
