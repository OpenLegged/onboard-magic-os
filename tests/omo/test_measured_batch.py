"""Measured and web batches share transforms without fabricating a floating base."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from omo._errors import AdapterError
from omo._kernel import native
from omo.contract import EFFORT, IDLE, Actuation, ImuSample, InputStatus, JointSample, RobotState
from omo.observations import Observations
from tests.omo.conftest import arm_xml

mujoco = pytest.importorskip("mujoco")


def binding(kind, dim, **config):
    from botlab.observations import ObservationProcessor

    processor = ObservationProcessor()
    processor.init({"dim": dim})
    return dict(type=kind, nodeId=kind, processor=processor, data=dict(dim=dim, **config))


def measurements(floating):
    model = mujoco.MjModel.from_xml_string(arm_xml(floating=floating))
    entries = {f"joint{i}": Actuation(i, model.nq - 2 + i, model.nv - 2 + i) for i in range(2)}
    imu = ImuSample(tuple(map(float, np.arange(1, 5) / np.sqrt(30))), (.2, -.3, .4), (.1, .2, 9.8))
    state = RobotState(
        "arm", 1, 0, 1., IDLE, (JointSample("joint1", -.2, .6, .3), JointSample("joint0", .4, -.9, .5)),
        (InputStatus("joint_state", True), InputStatus("imu", True)), imu,
    )
    return model, SimpleNamespace(actuation=entries, mode=EFFORT), state


@pytest.mark.skipif(native is None, reason="optional extension not built")
@pytest.mark.parametrize("floating", [False, True])
def test_measured_batch_matches_general_readers_and_preserves_snapshots(floating, monkeypatch):
    model, layout, state = measurements(floating)
    nodes = [
        binding("obs-dof-pos", 2, defaultAngles=[-.15, .1]),
        binding("obs-dof-vel", 2, scale=.05),
        dict(binding("obs-actions", 2), owner="arm"),
        binding("obs-base-ang-vel", 3, imuSensors=True),
        binding("obs-projected-gravity", 3),
        binding("obs-imu", 7),
    ]
    reads = Observations(model, layout, nodes)
    calls = []
    original = native.fill_observations

    def track(*args):
        calls.append(original(*args))
        return calls[-1]

    monkeypatch.setattr(native, "fill_observations", track)
    action = np.array([.5, -.1], np.float32)
    data = reads.fill(state, action, {}, simulation=False)
    assert calls == [True]
    np.testing.assert_array_equal(data.qpos[-2:], [.4, -.2])
    assert np.isnan(data.qpos[:-2]).all() and np.isnan(data.qvel[:-2]).all()
    held = [b["processor"].output_buffers[0] for b in nodes]
    frozen = [v.tobytes() for v in held]
    changed = replace(state, joints=state.joints[::-1], imu=replace(state.imu, angular_velocity=(3., 4., 5.)))
    reads.fill(changed, None, {}, simulation=False)
    assert calls == [True, True]
    assert reads.values()["obs-base-ang-vel"] == [3., 4., 5.]
    assert reads.values()["obs-imu"][-3:] == [3., 4., 5.]
    assert frozen == [v.tobytes() for v in held]
    reads._readers = ()
    reads.fill(state, action, {}, simulation=False)
    assert frozen == [b["processor"].output_buffers[0].tobytes() for b in nodes]


def test_recheck_model_only_on_selection_change_and_require_live_inputs(monkeypatch):
    from omo.real import measurements as checks

    model, layout, state = measurements(True)
    node = binding("obs-base-ang-vel", 3, scale=[1., 1., 1.])
    reads = Observations(model, layout, [node])
    calls = []
    validate = checks.validate_measurements

    def track(*args):
        calls.append(args[1])
        return validate(*args)

    monkeypatch.setattr(checks, "validate_measurements", track)
    reads.fill(state, None, {}, simulation=False)
    node["data"]["scale"][0] = 10.
    reads.fill(state, None, {}, simulation=False)
    assert reads.values()["obs-base-ang-vel"][0] == 2.
    without_imu = replace(state, imu=None, inputs=state.inputs[:1])
    with pytest.raises(AdapterError, match="requires a measured IMU"):
        reads.fill(without_imu, None, {}, simulation=False)
    with pytest.raises(AdapterError, match="state names"):
        reads.fill(replace(state, joints=state.joints[:1] * 2), None, {}, simulation=False)
    assert len(calls) == 1
    reads.bindings = [binding("obs-dof-pos", 2, indices=[1, 0])]
    reads.fill(without_imu, None, {}, simulation=False)
    assert len(calls) == 2
    np.testing.assert_array_equal(reads.values()["obs-dof-pos"], np.array([-.2, .4], np.float32))
