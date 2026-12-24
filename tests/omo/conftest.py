"""Sim2Real fixtures and helpers for a fictional two-joint BotLab project."""
from __future__ import annotations

import re
import sys
from pathlib import Path

import pytest

from omo import control_loop
from omo.contract import CONTROL, EFFORT, POSITION_PD, STOP, CommandFrame, Effort, PositionPd

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = ROOT / "docs" / "config" / "sim2real.yaml"
EXAMPLE = ROOT / "examples" / "arm"

BEHAVIORS = ("standby", "stop", "hold", "stand")
IO = ("joint_state", "imu", "joint_command", "rates", "qos", "clocks", "freshness")
LIMITS = ("position", "velocity", "effort", "gains", "slew")
PROTECTION = ("sender_watchdog", "hal_or_hardware_watchdog", "stop_receipt")


@pytest.fixture(autouse=True)
def no_control_loop_compilation(request, monkeypatch):
    """A service in a test never compiles the loop into the real home: in a fresh CI
    environment that takes longer than a test waits for a reply. test_control_loop
    exercises the compilation itself."""
    if request.module.__name__.rsplit(".", 1)[-1] != "test_control_loop":
        monkeypatch.setattr(control_loop, "compile_once",
                            lambda cancelled: "omo: the control loop is left to the test's controller")
        monkeypatch.setattr(control_loop, "require", lambda: None)


def hide_ros(monkeypatch):
    """Keep ROS-free and stand-in tests independent of the current board shell."""
    for key in ("OMO_ROS_VERSION", "ROS_VERSION"):
        monkeypatch.delenv(key, raising=False)
    for name in ("rclpy", "rospy", "omo._ros1_native"):
        monkeypatch.setitem(sys.modules, name, None)


def profile_path(project: Path) -> Path:
    path = project / "config" / "sim2real.yaml"
    path.parent.mkdir(exist_ok=True)
    return path


def direct_document():
    """Exercise the direct encoder independently of mapped output selectors."""
    from omo.adapter import load_manifest

    doc = load_manifest(EXAMPLE).document
    io = doc["io"]
    spec = io.pop("outputs")["motors"]
    spec.pop("joints")
    io["qos"]["joint_command"] = spec.pop("qos")
    io["joint_command"] = spec
    return doc


def complete_document() -> dict:
    return {
        "adapter": {"id": "example", "version": "1.0.0", "interface_version": 1},
        "robot": {
            "model": "Example X",
            "hardware_revision": "rev A",
            "model_asset": {"path": "assets/robot.xml", "sha256": "0" * 64},
        },
        "capabilities": {"sensors": ["joint_state", "imu"]},
        "joints": {
            "canonical_order": ["hip", "knee"],
            "vendor_map": {"hip": "Hip", "knee": "Knee"},
            "groups": {"legs": ["hip", "knee"]},
            "state_space": "joint",
            "command_space": "joint",
            "transmission_plugin": "identity",
        },
        "limits": {name: {"hip": [-1.0, 1.0]} for name in LIMITS},
        "behaviors": {name: {"mode": "position_pd"} for name in BEHAVIORS},
        "io": {
            **{name: {"topic": f"/example/{name}"} for name in IO},
            "joint_command": {
                "topic": "/example/joint_command",
                "fields": {key: key for key in ("position", "velocity", "effort", "kp", "kd")},
            },
        },
        "lifecycle": {
            "command_timeout_s": 2.0,
            "on_start": [{"command": ["down", "mc"]}, {"command": ["down", "policy_runtime"]}],
            "on_stop": [{"command": ["up", "policy_runtime"]}, {"command": ["up", "mc"]}],
        },
        "protection": {name: {"verified": True} for name in PROTECTION},
        "selfcheck": [{"check": "versions"}],
        "calibration": {
            "schema": "omo.calibration.v1",
            "device_id": "demo",
            "version": "1",
            "joints": {
                "hip": {"direction": 1, "zero_rad": 0.1},
                "knee": {"direction": -1, "zero_rad": 0},
            },
            "imu": {
                "sensor_to_body_wxyz": [1, 0, 0, 0],
                "gyro_bias_rad_s": [0, 0, 0],
                "accel_bias_m_s2": [0, 0, 0],
            },
        },
    }


def locate(document, path: str):
    """The container holding the last segment of a path such as ``a.b[0].c``."""
    *parents, key = re.findall(r"[^.\[\]]+|\[\d+\]", path)
    for part in parents:
        document = document[int(part[1:-1])] if part.startswith("[") else document[part]
    return document, int(key[1:-1]) if key.startswith("[") else key


def set_field(document, path: str, value) -> None:
    parent, key = locate(document, path)
    parent[key] = value


def remove_field(document, path: str) -> None:
    parent, key = locate(document, path)
    del parent[key]


# -- command frames ----------------------------------------------------------

def pd(q_des=0.0, kp=10.0, kd=0.5, dq_des=0.0, tau_ff=0.0, tau_min=-5.0, tau_max=5.0):
    """A PD target inside every limit the test robots declare."""
    return PositionPd(q_des, dq_des, kp, kd, tau_ff, tau_min, tau_max)


def control(sequence=1, targets=None, *, session="s1", generation=1, expires_at=1.0,
            mode=POSITION_PD, target_id="sim"):
    """A complete control frame for the two-joint arm used in the tests."""
    if targets is None:
        if mode == EFFORT:
            targets = (("joint0", Effort(0.7)), ("joint1", Effort(-1.2)))
        else:
            targets = (("joint0", pd()), ("joint1", pd(kp=20.0, kd=0.8)))
    return CommandFrame(
        target_id, generation, session, "omo", "run", sequence, expires_at,
        CONTROL, mode, tuple(targets),
    )


def stop(sequence=0, *, session="s1", generation=1, target_id="sim"):
    return CommandFrame(
        target_id, generation, session, "omo", "run", sequence, float("inf"),
        STOP, "", (),
    )


# -- a runnable BotLab project -------------------------------------------------

MAIN = (
    "from botlab import Simulation\n"
    "from controller import create_controller\n"
    "\n"
    "sim = Simulation.from_project()\n"
    "sim.run(create_controller(sim))\n"
)

# Opens the project and registers nothing: no compiled plan.
NO_PLAN_MAIN = "from botlab import Simulation\n\nsim = Simulation.from_project()\n"

ARM_CONFIG = dict(
    actionDimension=2, jointQposOffset=0, jointQvelOffset=0,
    policyJointOrder=[0, 1], motorJointOrder=[0, 1], defaultJointPositions=[0, 0],
    actionScale=1, kp=[10, 20], kd=[0.5, 0.8], effortLimit=[5, 7],
)


def arm_xml(*, floating=False, order=(0, 1), ctrlrange=""):
    """A two-joint arm under gravity with direct-torque actuators, declared
    in ``order``."""
    motors = "".join(f'<motor joint="joint{i}"{ctrlrange}/>' for i in order)
    root = "<freejoint/>" if floating else ""
    return f'''<mujoco>
  <option gravity="0 0 -9.81"/>
  <worldbody><body name="root" pos="0 0 1">{root}
    <geom type="sphere" size="0.05" mass="1"/>
    <body pos="0 0 -0.2"><joint name="joint0" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
      <body pos="0 0 -0.2"><joint name="joint1" axis="1 0 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
      </body>
    </body>
  </body></worldbody>
  <actuator>{motors}</actuator>
</mujoco>
'''


ARM_CONTROLLER = """from botlab import Robot, PolicyController, constant, project

project("OMO arm", control_hz=50, physics_hz=200)
robot = Robot("robot.xml", config={config!r})


def create_controller(sim):
    return PolicyController(robot, target=constant({target!r}).action())
"""

# A Python Controller.step project: it registers no compiled plan.
CUSTOM_CONTROLLER = """from botlab import Controller, Robot, project

project("OMO arm", control_hz=50, physics_hz=200)
robot = Robot("robot.xml", config={config!r})


class Hold(Controller):
    def reset(self):
        pass

    def step(self, observation, frame):
        return [0.0, 0.0]


def create_controller(sim):
    return Hold(robot)
"""


def write_arm_project(directory, *, floating=False, order=(0, 1), mapping=None,
                      ctrlrange="", main=MAIN, target=(0.2, -0.3),
                      controller=ARM_CONTROLLER) -> Path:
    """A graph project — a PolicyController holding ``target`` with per-joint
    PD, run at 50 Hz on 200 Hz physics — unless another ``controller`` source
    is given."""
    config = dict(
        ARM_CONFIG,
        jointQposOffset=7 if floating else 0,
        jointQvelOffset=6 if floating else 0,
    )
    if mapping is not None:
        config["actuatorJointOrder"] = mapping
    directory.mkdir(parents=True)
    (directory / "robot.xml").write_text(
        arm_xml(floating=floating, order=order, ctrlrange=ctrlrange), encoding="utf-8"
    )
    (directory / "controller.py").write_text(
        controller.format(config=config, target=list(target)), encoding="utf-8"
    )
    (directory / "main.py").write_text(main, encoding="utf-8")
    return directory


# Far enough from the start to saturate both joints, so the torque clip is
# part of what a comparison with the native runner covers.
FAR = (0.9, -1.4)


def native(project, steps=40):
    """What the native runner produces: state and torque after each step.
    Everything OMO runs the same project through is compared with this."""
    import numpy as np
    from botlab import open_headless

    records = []
    with open_headless(project) as run:
        for _ in range(steps):
            run.step()
            data = run.physics.data
            records.append(np.concatenate([data.qpos, data.qvel, data.ctrl]))
    return np.array(records)


def browser_info(model, *, extra_qpos=0, extra_qvel=0):
    from omo.contract import AdapterInfo

    return AdapterInfo.browser(nq=model.nq + extra_qpos, nv=model.nv + extra_qvel, nu=model.nu,
                               control_period=0.02, timestep=model.opt.timestep)


def browser_state(sample):
    """Use the scene arrays from a local snapshot without any joint mapping."""
    from dataclasses import replace

    from omo.contract import InputStatus

    return replace(sample, joints=(), imu=None, inputs=(InputStatus("simulation", True),))
