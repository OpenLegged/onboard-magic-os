"""The compiled observation program consumes live, validated state and the configuration it
was built from; what it leaves to the SDK's readers runs in order, and still checks."""

from dataclasses import replace
from functools import wraps
from types import SimpleNamespace

import numpy as np
import pytest
from botlab._runtime._observe import ObservationRunner

from omo._errors import AdapterError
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


class PlainReaders(ObservationRunner):
    """No compiled program: every binding goes through fill_observation, as before there was one."""

    def program(self, bindings, skip=()):
        model = self._model
        return SimpleNamespace(written=frozenset(), rest=(), skip=frozenset(skip), has_actions=False,
                               skipped=(), readopt=lambda: None, run=lambda *args: None,
                               qpos=np.zeros(model.nq), qvel=np.zeros(model.nv))


def test_live_values_match_unprepared_sdk_for_scoped_robot(scene):
    model, state = scene
    nodes = [
        binding("obs-base-height", 1), binding("obs-base-ang-vel", 3, rootAngularVelocityFrame="body"),
        binding("obs-projected-gravity", 3), binding("obs-actions", 2),
        binding("obs-dof-pos", 2, indices=[1, 0, 1], scale=[2.1, -3.1], defaultAngles=[1.0, 0.2]),
        binding("obs-dof-vel", 2, indices=[0, 1], scale=0.05),
    ]
    reads = Observations(model, None, nodes, web=True)
    previous = np.array([0.2, -0.0], dtype=np.float32)
    data = reads.fill(state, previous, {}, simulation=True)
    assert not data.qpos.flags.writeable and not data.qvel.flags.writeable
    assert reads._compiled[0].written == frozenset(range(len(nodes)))  # every node, in one call
    # Copies: the buffers are the program's, and it writes them again at the next step.
    first = [node["processor"].output_buffers[0].copy() for node in nodes]
    expected = [a.tobytes() for a in first]
    previous.fill(8)
    reads.fill(replace(state, qpos=(*state.qpos[:-1], 0.8)), previous, {}, simulation=True)
    assert reads.values()["obs-actions"] == [8, 8]
    reads._runner = PlainReaders(model)
    reads.reset()
    reads.fill(state, np.array([0.2, -0.0], np.float32), {}, simulation=True)
    assert expected == [node["processor"].output_buffers[0].tobytes() for node in nodes]


def test_in_place_mapping_changes_apply_after_a_reset_and_bad_samples_fail(scene):
    model, state = scene
    node = binding("obs-dof-pos", 2, indices=[0, 1], scale=[0.0, 1.0])
    reads = Observations(model, None, [node], web=True)
    reads.fill(state, None, {}, simulation=True)
    node["data"]["scale"][0] = -0.0
    reads.fill(state, None, {}, simulation=True)
    # The program was built from the configuration as it was: an edit in place is not seen.
    assert not np.signbit(reads.values()["obs-dof-pos"][0])
    reads.reset()
    reads.fill(state, None, {}, simulation=True)
    assert np.signbit(reads.values()["obs-dof-pos"][0])
    node["data"]["indices"][1] = 9
    reads.reset()
    with pytest.raises(ValueError, match="source index 9"):
        reads.fill(state, None, {}, simulation=True)
    with pytest.raises(AdapterError, match="non-finite simulation coordinates"):
        reads.fill(replace(state, qvel=(*state.qvel[:-1], float("nan"))), None, {}, simulation=True)
    with pytest.raises(AdapterError, match=r"qpos\[3:7\] is not a unit quaternion"):
        reads.fill(replace(state, qpos=(*state.qpos[:3], 2.0, 0.0, 0.0, 0.0, *state.qpos[7:])), None, {}, simulation=True)


def test_web_sensor_precedes_root_and_bad_previous_action_still_fails(scene):
    model, state = scene
    nodes = [binding("obs-base-ang-vel", 3, imuSensors=True), binding("obs-actions", 2)]
    reads = Observations(model, None, nodes, web=True)
    raw = np.array([4, 5, 6], dtype="<f4").tobytes()
    state = replace(state, sensors={"obs-base-ang-vel": (raw,)})
    reads.fill(state, None, {}, simulation=True)
    assert reads.values() == {"obs-base-ang-vel": [4, 5, 6], "obs-actions": [0, 0]}
    with pytest.raises(AdapterError, match=r"obs-actions.*last action value 2 must be finite"):
        reads.fill(state, np.array([1, 2, np.nan], np.float32), {}, simulation=True)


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
    with pytest.raises(ValueError, match=r"obs-actions.*finite"):
        reads.fill(state, np.array([0., np.inf], np.float32), {}, simulation=True)
    # A joint position past float32 overflows the observation: refused, naming the node.
    with pytest.raises(AdapterError, match=r"obs-dof-pos.*value 1 is not finite"):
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


def test_a_field_required_later_is_missed_at_the_next_state(scene):
    model, state = scene
    reads = Observations(model, None, [binding("obs-base-height", 1)], web=True)
    reads.fill(state, None, {}, simulation=True)
    reads.sim_fields.add("ctrl")  # the state's own names did not change, what is required did
    with pytest.raises(AdapterError, match="missing simulation fields: sim_data.ctrl"):
        reads.fill(state, None, {}, simulation=True)
