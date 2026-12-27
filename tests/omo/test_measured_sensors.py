"""Named hardware vectors use their own policy layout, never the simulator's sensor buffer."""

import json
import math
import struct
from dataclasses import replace
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError, AuthorityError
from omo.contract import POSITION_PD
from omo.real.step_wire import StepWire
from omo.real.worker import _layout
from tests.omo.test_step_wire import NAMES, ROLES, SESSION, STAMPS, STATE

MEASUREMENTS = {"foot_force": (.2, -.31, .4), "pressure": (.125,)}
LAYOUT = [["pressure", 1], ["foot_force", 3]]


@pytest.mark.parametrize("imu", [False, True])
def test_worker_negotiates_named_vectors_without_changing_source_stamps(imu):
    roles = ROLES if imu else ROLES[:1]
    specs = {"knee": {"joint": "joint0"}, "pad": {"sensor": "pressure", "size": 1},
             "load_cell": {"sensor": "foot_force", "size": 3}}
    manifest = SimpleNamespace(input_roles=roles, document={
        "joints": {"canonical_order": list(NAMES)}, "io": {"inputs": specs},
    })
    layout = _layout(manifest)
    assert layout["measurements"] == LAYOUT
    tx = StepWire(mode=POSITION_PD, **layout)
    rx = StepWire(mode=POSITION_PD, **json.loads(json.dumps(layout)))
    stamps = STAMPS[:len(roles)]
    state = replace(STATE, measurements=MEASUREMENTS, inputs=STATE.inputs[:len(roles)],
                    imu=STATE.imu if imu else None)
    payload = tx.pack_request(1., state, stamps, .003)
    assert tx.request_size == StepWire(NAMES, roles, POSITION_PD).request_size + 4 * 8
    assert payload[-32:] == struct.pack("<4d", .125, .2, -.31, .4)
    assert rx.unpack_request(payload, SESSION) == (1., state, stamps, .003)
    with pytest.raises(AuthorityError, match="non-finite"):
        rx.unpack_request(payload[:-8] + struct.pack("<d", math.inf), SESSION)


@pytest.mark.parametrize("layout", [
    [["", 3]], [["pressure", True]], [["pressure", 0]], [["pressure", 1], ["pressure", 1]],
    [["pressure", 1.5]], [["pressure"]], ["ab"],
])
def test_worker_rejects_invalid_sensor_layout(layout):
    with pytest.raises(AuthorityError, match="measurement layout"):
        StepWire(NAMES, ROLES, POSITION_PD, layout)


@pytest.mark.parametrize("vectors", [
    None, {}, {"pad": (1.,)}, {"pressure": (True,)}, {"pressure": (math.nan,)},
    {"pressure": (.5,), "extra": (1.,)}, {"pressure": [1.]}, {"pressure": (1., 2.)},
])
def test_worker_requires_exact_named_sample_on_every_step(vectors):
    wire = StepWire(NAMES, ROLES, POSITION_PD, [["pressure", 1]])
    with pytest.raises(AuthorityError):
        wire.pack_request(1., replace(STATE, measurements=vectors), STAMPS, .001)


def _replay(tmp_path, signal, *, metric=False):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    from omo.replay import ReplayController
    from tests.omo.conftest import write_arm_project
    from tests.omo.test_replay import controller

    source = controller(signal)
    if metric:
        source = source.replace(
            "    return PolicyController(robot, ",
            '    return PolicyController(robot, metrics={{"load": robot.sensor_data("pressure", size=1)}}, ',
        )
    return ReplayController(write_arm_project(tmp_path / "arm", controller=source))


def test_sensor_data_feeds_measured_controller_without_mjcf_sensor_or_imu(tmp_path):
    signal = ('concat([robot.sensor_data("pressure", size=1), '
              'robot.mujoco("sensor.data", 3, target="foot_force", scale=2).at(1)])')
    with _replay(tmp_path, signal) as replay:
        assert replay.project.physics.model.nsensor == 0
        wire = StepWire(NAMES, ROLES[:1], POSITION_PD, LAYOUT)
        state = replace(STATE, inputs=STATE.inputs[:1], imu=None, measurements=MEASUREMENTS)
        payload = wire.pack_request(1., state, STAMPS[:1], .001)
        _, decoded, _, _ = wire.unpack_request(payload, SESSION)
        frame = replay.compute(decoded)
        assert [target.q_des for _, target in frame.targets] == pytest.approx([.125, -.62])

        missing = replace(decoded, sequence=2, stamp=101., measurements={"foot_force": (.1, .2, .3)})
        with pytest.raises(AdapterError, match="pressure"):
            replay.compute(missing)


@pytest.mark.parametrize("vectors", [
    None, {}, {"pad": (.3,)}, {"pressure": (.1, .2)}, {"pressure": (math.inf,)},
    {"pressure": (False,)}, {"pressure": (1e60,)}, {"pressure": [.25]},
])
def test_policy_cannot_substitute_missing_or_malformed_pressure(tmp_path, vectors):
    with _replay(tmp_path, 'concat([robot.sensor_data("pressure", size=1), constant([0])])') as replay:
        with pytest.raises(AdapterError, match="pressure"):
            replay.compute(replace(STATE, measurements=vectors))


def test_named_sensor_cannot_supply_raw_simulation_fields_or_replace_required_imu(tmp_path):
    state = replace(STATE, inputs=STATE.inputs[:1], imu=None, measurements=MEASUREMENTS)
    with _replay(tmp_path / "raw", 'robot.mujoco("sensordata", 2)') as replay:
        with pytest.raises(AdapterError, match="missing measured observations: sensordata"):
            replay.compute(state)
    signal = 'concat([robot.sensor_data("pressure", size=1), robot.base_angular_velocity().at(0)])'
    with _replay(tmp_path / "imu", signal) as replay:
        with pytest.raises(AdapterError, match="requires a measured IMU"):
            replay.compute(state)


def test_optional_sensor_metric_selected_only_when_mapped_and_kept_out_of_simulation(tmp_path):
    from omo.sim import SimAdapter

    with _replay(tmp_path, "robot.joint_position()", metric=True) as replay:
        replay.compute(STATE)
        assert replay.project.telemetry()["metrics"] == {}
        replay.reset()
        replay.compute(replace(STATE, measurements=MEASUREMENTS))
        assert replay.project.telemetry()["metrics"] == {"load": .125}
        replay.reset()
        physics = replay.project.physics
        snapshot = SimAdapter(physics.model, physics.data).snapshot()
        with pytest.raises(AdapterError, match="hardware measurements"):
            replay.compute(replace(snapshot, measurements=MEASUREMENTS))
