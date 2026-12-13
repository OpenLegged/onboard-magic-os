"""One runtime gravity reference across simulation, web HIL and measured policy frames."""

import struct
from contextlib import closing
from dataclasses import replace

import pytest

from omo._errors import AdapterError
from omo.botlab_project import CompiledProject
from omo.contract import ImuSample, InputStatus
from omo.gravity_guard import load_gravity_guard
from omo.sim import SimAdapter
from tests.omo.conftest import ARM_CONTROLLER, browser_info, browser_state, write_arm_project

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


def guarded_project(tmp_path, controller=ARM_CONTROLLER):
    path = write_arm_project(tmp_path / "arm", floating=True, controller=controller)
    (path / "config").mkdir()
    (path / "config/sim2real.yaml").write_text("unused: [", encoding="utf-8")
    (path / "config/runtime.yaml").write_text(
        "gravity_guard: {reference: gravity.csv, threshold_deg: 30.0, count_threshold: 2}\n", encoding="utf-8",
    )
    (path / "gravity.csv").write_text("frame_id,gx,gy,gz\n0,0,0,-1\n1,0,0,1\n", encoding="utf-8")
    return path


@pytest.mark.parametrize("backend", ["sim", "hil", "measured"])
def test_same_gravity_reference_counts_policy_frames_and_latches_until_reset(tmp_path, backend):
    signal = "robot.projected_gravity()[[0, 2]]"
    path = guarded_project(tmp_path, ARM_CONTROLLER.replace("constant({target!r})", signal))
    with closing(CompiledProject(path)) as project:
        model = project.physics.model
        project.prepare(browser_info(model) if backend == "hil" else None)
        sim = SimAdapter(model, project.physics.data)
        state = sim.snapshot()
        if backend == "hil":
            state = browser_state(state)
        if backend == "measured":
            imu = ImuSample((1, 0, 0, 0), (0, 0, 0), (0, 0, 9.81))
            state = replace(sim.state(), imu=imu, inputs=(*sim.state().inputs, InputStatus("imu", True)))

        def step():
            return project.compute(state, simulation=backend != "measured")

        for _ in range(2):
            for _ in range(2):
                step()
                assert project.action.tolist() == [0.0, -1.0]
            with pytest.raises(AdapterError, match="gravity_guard triggered at frame 2"):
                step()
            with pytest.raises(AdapterError, match="already triggered"):
                step()
            project.reset()


def test_hil_guard_uses_the_page_gravity_sample_even_when_base_pose_differs(tmp_path):
    signal = "robot.projected_gravity(imu_sensors=True)[[0, 2]]"
    path = guarded_project(tmp_path, ARM_CONTROLLER.replace("constant({target!r})", signal))
    with closing(CompiledProject(path)) as project:
        model = project.physics.model
        project.prepare(browser_info(model))
        state = browser_state(SimAdapter(model, project.physics.data).snapshot())
        node = project.web_subscription()["sensors"][0]["id"]

        def sample(z):
            frame = replace(state, sensors={node: (struct.pack("<3f", 0, 0, z),)})
            project.compute(frame, simulation=True)

        with pytest.raises(AdapterError, match="unit projected gravity"):
            sample(0)
        for z in (-1, 1, 1, 1):
            sample(z)
            assert project.action.tolist() == [0.0, z]


def test_guard_without_projected_observation_requires_orientation(tmp_path):
    with closing(CompiledProject(guarded_project(tmp_path))) as project:
        project.prepare()
        sim = SimAdapter(project.physics.model, project.physics.data)
        with pytest.raises(AdapterError, match="IMU"):
            project.compute(sim.state(), simulation=False)
        project.compute(sim.snapshot(), simulation=True)
        assert project.action.tolist() == pytest.approx([0.2, -0.3])


def test_guard_is_opt_in_and_rejects_escaping_references(tmp_path):
    path = guarded_project(tmp_path)
    outside = tmp_path / "outside.csv"
    (path / "gravity.csv").rename(outside)
    (path / "gravity.csv").symlink_to(outside)
    with pytest.raises(AdapterError, match="within the project"):
        load_gravity_guard(path)
    runtime = path / "config/runtime.yaml"
    runtime.write_text("gravity_guard: null\n", encoding="utf-8")
    with pytest.raises(AdapterError, match="gravity_guard"):
        load_gravity_guard(path)
    runtime.write_text("other: {gravity_guard: null}\n", encoding="utf-8")
    assert load_gravity_guard(path) is None
