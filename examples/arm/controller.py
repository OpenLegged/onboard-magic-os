from botlab import PolicyController, Robot, constant, project, read_config

runtime = read_config("config/runtime.yaml")
project(runtime["name"], control_hz=runtime["control_hz"], physics_hz=runtime["physics_hz"])
robot = Robot("assets/robot.xml", preset="arm.preset.yaml")


def create_controller(sim):
    return PolicyController(robot, target=constant([0.9, -1.4]).action())
