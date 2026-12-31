"""Drive the isolated policy of a fictional arm without ROS or an actuator port."""
from contextlib import closing, contextmanager
from dataclasses import replace

import pytest

from omo import _clock as time
from omo._errors import AuthorityError
from omo.adapter import load_manifest
from omo.contract import JointSample
from omo.real.keyboard import KeyboardSender
from omo.real.worker import open_policy
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_step_wire import STATE

CONTROLLER = '''from botlab import PolicyController, Robot, concat, project

project("OMO arm", control_hz=50, physics_hz=200, parameters=dict(
    target_velocity=dict(default=0.35, range=[-0.4, 0.8]),
    target_yaw_rate=dict(default=0.65, range=[-1.55, 1.55]),
))
robot = Robot("robot.xml", preset="arm.preset.yaml")


def create_controller(sim):
    drive = robot.commands(
        "target_velocity", 0, "target_yaw_rate",
        keyboard=dict(bindings=dict(
            target_velocity=dict(increase="KeyW", decrease="KeyS"),
            target_yaw_rate=dict(increase="ArrowLeft", decrease="ArrowRight"),
        )),
        magnitude=["target_velocity", "target_yaw_rate"], ramp_rate=1.5,
    )
    vx, yaw = drive.at(0), drive.at(2)
    metrics = dict(command_vx=vx, command_yaw=yaw)
    {phase}
    return PolicyController(robot, target=concat([vx, yaw]).action(), metrics=metrics)
'''


@contextmanager
def drive(project, guard, *, startup=False, source=CONTROLLER):
    # A measured joint switches this test project between startup and running.
    phase = 'metrics["startup_phase"] = robot.joint_position().at(0) + 4' if startup else ''
    (project / "controller.py").write_text(source.format(phase=phase))
    guard.clock = time.monotonic
    with closing(KeyboardSender(load_manifest(project).keyboard)) as sender, open_policy(
        project, lambda: True, guard, keyboard_fd=sender.reader.fileno()
    ) as link:
        assert link.keyboard

        def step(*keys, reset=False, position=0.):
            time.sleep(max(0., link.due - guard.clock()))
            tick = guard.clock()
            if not sender.awaiting_keys:
                assert sender.send(list(keys), tick, reset=reset)
            # The SDK ramps on measurement time, independent of IPC jitter.
            stamp = STATE.stamp + link.sequence * .02
            joints = (JointSample("joint0", position, 0., 0.), JointSample("joint1", 0., 0., 0.))
            state = replace(STATE, stamp=stamp, joints=joints)
            link.request(guard, (state, None, (stamp, stamp), .001), guard.clock())
            deadline = guard.clock() + 2
            while True:
                frame = link.poll(guard)
                assert not link.end, link.end
                if frame:
                    break
                assert guard.clock() < deadline, "missing policy frame"
                time.sleep(.001)
            report = link.report(frame.sequence)
            while report is None and guard.clock() < deadline:
                report = link.report(frame.sequence)
            assert report and tick <= report["drive_tick"] <= guard.clock()
            sender.bind(report["drive_keys"])
            metrics = report["metrics"]
            assert [t.q_des for _, t in frame.targets] == pytest.approx(
                [metrics["command_vx"], metrics["command_yaw"]]
            )
            return report

        yield step


def test_live_project_selects_custom_axes_and_discrete_actions(project, rig):
    source = CONTROLLER.replace("target_velocity", "forward_velocity").replace("KeyW", "KeyI")
    source = source.replace("    {phase}", '''
    action = robot.commands(keyboard=dict(mappings=[dict(key="KeyX", value=1), dict(key="KeyZ", value=2)]))
    metrics["action"] = action.at(0)
    ''')
    with (project / "config/sim2real.yaml").open("a") as stream:
        stream.write("\nteleop:\n  keyboard:\n    axes: [forward_velocity]\n    actions: [KeyX]\n")
    with drive(project, rig.guard, source=source) as step:
        assert set(step()["drive_keys"]) == {"KeyI", "KeyS", "KeyX"}
        assert step("KeyI", "KeyX")["metrics"] == pytest.approx(dict(command_vx=.03, command_yaw=0., action=1.))
        assert step("KeyI")["metrics"]["action"] == 0.
        assert step(reset=True)["metrics"] == dict(command_vx=0., command_yaw=0., action=0.)


def test_unbound_action_fails_before_worker_ready(project, rig):
    with (project / "config/sim2real.yaml").open("a") as stream:
        stream.write("\nteleop: {keyboard: {actions: [KeyR]}}\n")
    with pytest.raises(AuthorityError, match=r"teleop.keyboard.actions.*KeyR"):
        with drive(project, rig.guard):
            pytest.fail("the worker must reject an unbound action before takeover")


def test_keyboard_drives_bound_axes_and_reset_clears_ramps(project, rig):
    with drive(project, rig.guard) as step:
        assert set(step()["drive_keys"]) == {"KeyW", "KeyS", "ArrowLeft", "ArrowRight"}
        held = ("KeyW", "ArrowRight")
        assert step(*held)["metrics"] == pytest.approx(dict(command_vx=.03, command_yaw=-.03))
        assert step(*held)["metrics"] == pytest.approx(dict(command_vx=.06, command_yaw=-.06))
        # A normal release decelerates. Losing focus clears both axes at once.
        assert step()["metrics"] == pytest.approx(dict(command_vx=.03, command_yaw=-.03))
        step(*held)
        assert step(reset=True)["metrics"] == dict(command_vx=0., command_yaw=0.)
        assert step("KeyS")["metrics"]["command_vx"] == pytest.approx(-.03)


def test_worker_gates_keyboard_until_a_completed_stage_five_step(project, rig):
    with drive(project, rig.guard, startup=True) as step:
        first = step("KeyW")
        assert first["metrics"]["startup_phase"] == 4
        assert not first["drive_keys"]
        ready = step("KeyW", position=1.)
        assert ready["metrics"]["startup_phase"] == 5
        assert ready["metrics"]["command_vx"] == 0.
        assert "KeyW" in ready["drive_keys"]
        assert step("KeyW", position=1.)["metrics"]["command_vx"] == pytest.approx(.03)
