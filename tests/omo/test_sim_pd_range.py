"""A simulated PD reference can exceed a joint stop without changing the stop."""

from contextlib import closing
from unittest.mock import patch

import pytest
import yaml

from omo._errors import AdapterError
from omo.adapter import load_manifest
from omo.botlab_project import CompiledProject
from omo.bus import MemoryBus
from omo.host import ControlHost
from omo.replay import ReplayController
from omo.sim import SimAdapter
from omo.sim.node import SimNode
from tests.omo.conftest import (
    ARM_CONTROLLER,
    EXAMPLE,
    control,
    pd,
    profile_path,
    write_arm_project,
)

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


def arm(tmp_path, check_range):
    controller = ARM_CONTROLLER.replace("config={config!r}", 'preset="arm.preset.yaml"')
    path = write_arm_project(tmp_path / "arm", target=(0.75, 0.0), controller=controller)
    preset = yaml.safe_load((EXAMPLE / "arm.preset.yaml").read_text())
    preset["limitPdTargetToJointRange"] = check_range
    (path / "arm.preset.yaml").write_text(yaml.safe_dump(preset))
    model = path / "robot.xml"
    model.write_text(model.read_text().replace(
        '<joint name="joint0"', '<joint name="joint0" limited="true" range="-20 20"',
    ))
    profile_path(path).write_bytes((EXAMPLE / "config/sim2real.yaml").read_bytes())
    (path / "config/runtime.yaml").write_text("control_hz: 50\n")
    return path


def test_simulation_only_setting_keeps_joint_stops_and_torque_checks(tmp_path):
    path = arm(tmp_path, False)
    profile_path(path).write_text("unreadable: [")
    with ControlHost(path) as host:
        host.start()
        assert host.tick().receipt.accepted
        assert host.adapter.model.jnt_limited[0]
        assert host.adapter.model.jnt_range[0, 1] == pytest.approx(0.34906585)
        assert host.adapter.limits["joint0"].position is None
        assert host.adapter.data.ctrl[0] == pytest.approx(5.0)
    with closing(CompiledProject(path)) as project:
        adapter = SimNode(MemoryBus(), project).adapter
        assert adapter.model.jnt_limited[0]
        assert adapter.command(control(targets=(("joint0", pd(q_des=0.75)), ("joint1", pd())))).accepted
        assert not adapter.command(control(2, targets=(
            ("joint0", pd(q_des=float("nan"))), ("joint1", pd()),
        ))).accepted


def test_replay_uses_shared_range_setting_for_simulation_and_preset_bound_device(tmp_path):
    path = arm(tmp_path, False)
    with ReplayController(path) as replay:
        sim = SimAdapter(replay.project.physics.model, replay.project.physics.data)
        assert dict(replay.compute(sim.snapshot()).targets)["joint0"].q_des == 0.75
        replay.reset()
        assert dict(replay.compute(sim.state()).targets)["joint0"].q_des == sim.model.jnt_range[0, 1]
        assert replay.project.output.clipped_joints == ["joint0"]
        replay.reset()
        assert dict(replay.compute(sim.snapshot()).targets)["joint0"].q_des == 0.75
        assert replay.project.output.clipped_joints == []
    with ReplayController(path, manifest=load_manifest(path)) as replay:
        sim = SimAdapter(replay.project.physics.model, replay.project.physics.data)
        assert dict(replay.compute(sim.state()).targets)["joint0"].q_des == 0.75


def test_sim_adapter_still_rejects_external_out_of_range_setpoints(tmp_path):
    with closing(CompiledProject(arm(tmp_path, True))) as project:
        adapter = SimNode(MemoryBus(), project).adapter
        receipt = adapter.command(control(targets=(("joint0", pd(q_des=0.75)), ("joint1", pd()))))
        assert not receipt.accepted
        assert "q_des" in receipt.reason


@pytest.mark.parametrize("override", [True, False])
def test_explicit_preset_precedes_legacy_runtime_for_simulation_and_device(tmp_path, override):
    path = arm(tmp_path, not override)
    (path / "config/runtime.yaml").write_text(yaml.safe_dump({
        "control_hz": 50, "limit_pd_target_to_joint_range": override,
    }))
    with ControlHost(path) as host:
        host.start()
        expected = 0.75 if override else host.adapter.model.jnt_range[0, 1]
        with patch.object(host.adapter, "command", wraps=host.adapter.command) as send:
            for _ in range(2):
                assert host.tick().receipt.accepted
                frame = send.call_args.args[0]
                assert dict(frame.targets)["joint0"].q_des == expected
    with ReplayController(path, manifest=load_manifest(path)) as replay:
        sim = SimAdapter(replay.project.physics.model, replay.project.physics.data)
        assert dict(replay.compute(sim.state()).targets)["joint0"].q_des == expected


@pytest.mark.parametrize("value", [None, "false", 0, 1, {}])
def test_preset_requires_a_boolean(tmp_path, value):
    path = arm(tmp_path, value)
    with pytest.raises(AdapterError, match="limitPdTargetToJointRange"):
        ControlHost(path)


@pytest.mark.parametrize("text", ["null", '"false"', "no", "0", "1", "{}"])
def test_runtime_override_requires_a_boolean(tmp_path, text):
    path = arm(tmp_path, False)
    (path / "config/runtime.yaml").write_text(f"limit_pd_target_to_joint_range: {text}\n")
    with pytest.raises(AdapterError, match="limit_pd_target_to_joint_range"):
        ControlHost(path)
