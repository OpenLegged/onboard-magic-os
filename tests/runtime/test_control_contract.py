"""The controller consumes a frame and emits buffers without owning the clock."""

import json
from types import SimpleNamespace

import pytest

from botlab import ControllerInput, ControllerOutput, open_headless
from botlab._runtime import _command_input
from tests.test_headless import IDENTITY_ONNX, _pendulum_project

np = pytest.importorskip("numpy")
pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


def _project(tmp_path, controller):
    project = _pendulum_project(tmp_path / "project", IDENTITY_ONNX)
    path = project / "controller.py"
    declarations = path.read_text().partition("def create_controller")[0]
    path.write_text(declarations + controller)
    return project


def test_custom_step_uses_one_external_frame_and_restores_live_inputs(tmp_path):
    project = _project(tmp_path, '''
from botlab import Controller, Sensor

camera = Sensor("pole", config={"outputMode": "depth", "width": 2, "height": 1})

def create_controller(sim):
    robot.bind_observations(xyz=robot.body_position("pole"))

    class Custom(Controller):
        async def step(self, sample, frame):
            assert sample == robot.observe()
            assert sample["joint_torque"] == [0.75]
            assert sample["xyz"] == [1., 2., 3.]
            assert camera.observe()["data"] == [0.25, 0.5]
            assert robot.key_pressed("KeyW")
            value = sample["joint_position"][0] + sim.parameters.get("gain")
            sim.metrics.update({"value": value})
            sim.emit_scene({"value": value})
            return await actor.predict([value])

    return Custom(robot)
''')
    with open_headless(project) as run:
        session = run.session
        session.reset_for_run(reset_physics=False)
        session._physics = None  # A controller must never read the local simulator after registration.
        data = SimpleNamespace(qpos=[0.25], qvel=[0.5], ctrl=[0.], actuator_force=[0.75], time=0.)

        def sample(last, parameter):
            assert last is None and parameter("gain") == 2.
            assert session.controller_fields() == {"ctrl", "actuator_force"}
            for binding in session.observation_bindings():
                slots = [[0.25, 0.5]] if binding["type"] == "obs-camera" else [[1., 2., 3.]]
                binding["processor"].set_data_all(slots)
            return data

        inputs = ControllerInput(index=0, fill_observations=sample, parameters={"gain": 2.},
                                 commands=[{"type": "keys", "pressed": ["KeyW"]}])
        before = _command_input.pressed_keys()
        result = session.compute_control(inputs)
        assert isinstance(result, ControllerOutput)
        assert result.control.tolist() == [2.25]
        assert result.substep_pd is None
        assert result.frame.index == 0 and not result.completed
        assert result.metrics == {"value": 2.25}
        assert result.scene_events == [{"value": 2.25}]
        assert result.calls == 1 and result.inference_ms > 0
        assert result.claimed_keys == ["KeyW"]
        assert session._fill_parameters("gain") == 1 and _command_input.pressed_keys() == before
        assert data.ctrl == [0.] and run.physics.data.time == 0


def test_discard_output_and_resample_once_on_reset(tmp_path):
    project = _project(tmp_path, '''
def create_controller(sim):
    def modify(action, frame):
        assert robot.key_pressed("space")
        if frame.index == 5:
            sim.request_reset("restart")
        sim.emit_scene({"index": frame.index})
        return [action[0] + sim.parameters.get("gain")]
    return PolicyController(robot, control=robot.commands("gain").action(modify=modify))
''')
    with open_headless(project) as run:
        session = run.session
        session.reset_for_run(reset_physics=False)
        session._physics = None
        actions = []
        resets = []
        declarations = json.dumps(session.command_plans())

        def sample(last, parameter):
            from botlab._runtime._observations import fill_observation

            actions.append(last)
            for binding in session.observation_bindings():
                fill_observation(binding, {"model": None, "data": None, "parameters": parameter})

        def reset(reason, spec):
            resets.append((reason, spec))
            return 0.

        result = session.compute_control(ControllerInput(
            index=5, last_action=[-1.], fill_observations=sample, reset=reset,
            parameters={"gain": 2.}, commands=[{"type": "keys", "pressed": ["Space"]}],
        ))
        assert actions == [[-1.], None]
        assert resets == [("restart", None)]
        assert result.scene_events == [{"index": 0}]
        assert result.frame.index == 0 and list(result.control) == [4.]
        assert result.readback == {"gain": 2.}
        assert result.claimed_keys == ["Space"]
        assert json.dumps(session.command_plans()) == declarations
        assert run.physics.data.time == 0 and run.physics.data.ctrl.tolist() == [0.]
        with pytest.raises(RuntimeError, match="sample rejected"):
            def fail(last, parameter):
                assert session.key_pressed("KeyW") and parameter("gain") == 0
                raise RuntimeError("sample rejected")

            session.compute_control(ControllerInput(
                index=6, fill_observations=fail, parameters={"gain": 0.},
                commands=[{"type": "keys", "pressed": ["KeyW"]}],
            ))
        assert session._fill_parameters("gain") == 1
        assert not session.key_pressed("KeyW")


@pytest.mark.parametrize("count", [0, 2])
def test_callback_ctrl_width_is_independent_of_scalar_joint_count(tmp_path, count):
    project = _project(tmp_path, '''
from botlab import Controller
class Custom(Controller):
    def step(self, sample, frame):
        return [0.125] * WIDTH

def create_controller(sim):
    return Custom(robot)
'''.replace("WIDTH", str(count)))
    controller = project / "controller.py"
    controller.write_text(controller.read_text().replace('"actionDimension": 1', f'"actionDimension": {count}'))
    model = project / "assets/robot.xml"
    actuator = '<position joint="hinge" ctrlrange="-1 1"/>'
    model.write_text(model.read_text().replace(actuator, actuator * count))
    with open_headless(project) as run:
        assert run.step().action_buffers() == {"ctrl": [0.125] * count}
        assert run.physics.data.time == pytest.approx(0.02)


def test_callback_motion_reset_maps_joints_and_restarts_at_the_requested_clock(tmp_path):
    from tests.conftest import write_motion_npz

    project = _project(tmp_path, '''
from botlab import Controller, Motion
motion = Motion("assets/clip.npz", name="move")

def create_controller(sim):
    class Move(Controller):
        def step(self, sample, frame):
            if frame.index == 8:
                sim.reset_to(motion, frame=2, root_body=0, joint_indices=[1], reason="switch")
            return self.robot.position_pd(sample["joint_position"], kp=4., kd=1., effort_limit=10.)

    return Move(robot)
''')
    write_motion_npz(project / "assets/clip.npz", dofs=2)
    with open_headless(project) as run:
        session = run.session
        session.reset_for_run(reset_physics=False)
        session._physics = None
        data = SimpleNamespace(qpos=[0.25], qvel=[0.], ctrl=[0.], actuator_force=[0.], time=0.)

        def reset(reason, spec):
            assert reason == "switch"
            assert spec == {"motionId": "move", "frame": 2, "rootBody": 0, "jointIndices": [1]}
            data.qpos = [0.75]
            return 2 / 50

        step = session.compute_control(ControllerInput(
            index=8, fill_observations=lambda *_: data, reset=reset,
        ))
        assert step.frame.index == 2 and step.frame.time == pytest.approx(2 / 50)
        assert step.action_buffers() == {"substepPd": {
            "target": [0.75], "kps": [4.], "kds": [1.],
            "effortMin": [-10.], "effortMax": [10.],
            "ctrlIndices": [0], "qposIndices": [0], "qvelIndices": [0],
        }}


def test_group_modifiers_and_mixed_payloads_preserve_external_ctrl(tmp_path):
    from tests.test_native_run_multirobot import NATIVE_GROUP_CONTROLLER
    from tests.test_native_run_multirobot import _project as group_project

    declarations = NATIVE_GROUP_CONTROLLER.partition("def create_controller")[0]
    project = group_project(tmp_path, declarations + '''
from botlab import PolicyController, constant

def create_controller(sim):
    def raw(action, frame):
        return [action[0] + frame.index]

    async def target(action, frame):
        return [action[0] - frame.index]

    return [
        PolicyController(second, target=constant([3.]).action(modify=target),
                         kp=5., kd=1., effort_limit=10.),
        PolicyController(first, control=constant([2.]).action(modify=raw)),
    ]
''')
    with open_headless(project) as run:
        session = run.session
        session.reset_for_run(reset_physics=False)
        assert session.controller_fields() == {"ctrl"}
        session._physics = None
        data = SimpleNamespace(ctrl=[0., 0.25], qpos=run.physics.data.qpos.copy(),
                               qvel=run.physics.data.qvel.copy())

        def sample(last, parameters):
            from botlab._runtime._observations import fill_observation

            for binding in session.observation_bindings():
                fill_observation(binding, {"model": run.physics.model, "data": data, "parameters": parameters})
            return data

        result = session.compute_control(ControllerInput(index=1, fill_observations=sample))
        assert result.action_buffers() == {
            "ctrl": [3., 0.25],
            "substepPd": {
                "target": [2.], "kps": [5.], "kds": [1.],
                "effortMin": [-10.], "effortMax": [10.],
                "ctrlIndices": [1], "qposIndices": [15], "qvelIndices": [13],
            },
        }
        assert data.ctrl == [0., 0.25] and run.physics.data.time == 0.


def test_motion_channels_are_immutable_and_shared_only_during_one_compile(tmp_path, monkeypatch):
    from botlab._runtime._physics import MujocoPhysics
    from tests.conftest import write_motion_npz
    from tests.test_native_run_multirobot import NATIVE_GROUP_CONTROLLER
    from tests.test_native_run_multirobot import _project as group_project

    declarations = NATIVE_GROUP_CONTROLLER.partition("def create_controller")[0]
    project = group_project(tmp_path, declarations + '''
from botlab import Motion, PolicyController, clock
clip = Motion("clip.npz")

def create_controller(sim):
    def make(robot, offset):
        time = clock(unit="steps") * 0.02 + offset
        values = clip.sample(time, channel="joint_position", indices=["joint_0"])
        return PolicyController(robot, control=values.action())
    return [make(first, 0.0), make(second, 0.02)]
''')
    original = MujocoPhysics.load_motion
    calls = []

    def load(self, source):
        calls.append(source)
        return original(self, source)

    monkeypatch.setattr(MujocoPhysics, "load_motion", load)
    for index, frames in enumerate((4, 5)):
        write_motion_npz(project / "clip.npz", frames=frames, dofs=1)
        with open_headless(project) as run:
            samples = []
            for plan in run.session.compiled_plans():
                node, = [n for n in plan["nodes"] if n["type"] == "proc-motion-sample"]
                samples.append((node["data"]["motionData"], plan["executor"].get_processor(node["id"])))
            (clip, first), (other_clip, second) = samples
            assert len(calls) == index + 1
            assert clip is other_clip and clip["frame_count"] == frames
            assert first is not second and not np.shares_memory(first.output_buffers[0], second.output_buffers[0])
            assert np.shares_memory(first._frames, second._frames)
            with pytest.raises(TypeError):
                clip["fps"] = 0
            with pytest.raises(ValueError, match="read-only"):
                clip["joint_position"][0] = 0
            np.testing.assert_allclose(run.step().control, clip["joint_position"][:2])
            np.testing.assert_allclose(run.step().control, clip["joint_position"][1:3], rtol=1e-6)
