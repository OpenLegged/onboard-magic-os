"""Small controller project shared by deployment and accelerator tests."""
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
IDENTITY_ONNX = (TESTS_DIR / "assets" / "identity.onnx").read_bytes()
NEGATE_ONNX = (TESTS_DIR / "assets" / "negate.onnx").read_bytes()

PENDULUM_MJCF = """<mujoco>
  <worldbody>
    <body name="pole">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -1" size="0.05" mass="1"/>
    </body>
  </worldbody>
  <actuator>
    <position joint="hinge" ctrlrange="-1 1"/>
  </actuator>
</mujoco>
"""

# The identity model passes its observation through, so the recorded action IS
# the commands observation — the declared parameter's current value.
CONTROLLER = '''\
from botlab import Model, PolicyController, Robot, concat, project

project("Headless Duck", control_hz=50, physics_hz=200,
        parameters={"gain": {"default": 1.0, "range": [0.0, 2.0]}})
robot = Robot("assets/robot.xml", config={
    "actionDimension": 1,
    "jointQposOffset": 0,
    "jointQvelOffset": 0,
    "policyJointOrder": [0],
    "motorJointOrder": [0],
    "defaultJointPositions": [0.0],
    "actionScale": 1.0,
})
actor = Model("assets/policy.onnx")

def create_controller(sim):
    observation = concat([robot.commands("gain")])
    action = actor(observation).action()
    control = robot.default_angles + robot.action_scale * action[robot.motor_order]
    return PolicyController(robot, control=control)
'''

MAIN = (
    "from botlab import Simulation\n"
    "from controller import create_controller\n"
    "\n"
    "sim = Simulation.from_project()\n"
    "sim.run(create_controller(sim))\n"
)


def _pendulum_project(directory: Path, model_bytes: bytes) -> Path:
    # The project layout the editor and the packager's loader (load_project)
    # both require: binary resources under assets/, sources outside it.
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "controller.py").write_text(CONTROLLER, encoding="utf-8")
    (directory / "main.py").write_text(MAIN, encoding="utf-8")
    assets = directory / "assets"
    assets.mkdir()
    (assets / "robot.xml").write_text(PENDULUM_MJCF, encoding="utf-8")
    (assets / "policy.onnx").write_bytes(model_bytes)
    return directory


def _project(tmp_path, controller):
    project = _pendulum_project(tmp_path / "project", IDENTITY_ONNX)
    path = project / "controller.py"
    declarations = path.read_text().partition("def create_controller")[0]
    path.write_text(declarations + controller)
    return project
