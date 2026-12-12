from botlab import PolicyController, Robot, constant, project

project("OMO arm", control_hz=50, physics_hz=200)
robot = Robot(
    "assets/robot.xml",
    config={
        "actionDimension": 2,
        "jointQposOffset": 0,
        "jointQvelOffset": 0,
        "policyJointOrder": [0, 1],
        "motorJointOrder": [0, 1],
        "defaultJointPositions": [0, 0],
        "actionScale": 1,
        "kp": [10, 20],
        "kd": [0.5, 0.8],
        "effortLimit": [5, 7],
    },
)


def create_controller(sim):
    return PolicyController(robot, target=constant([0.9, -1.4]).action())
