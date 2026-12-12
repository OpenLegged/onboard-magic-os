from botlab import Model, PolicyController, Robot, concat, constant, project

project("OMO arm", control_hz=50, physics_hz=200)
robot = Robot(
    "assets/robot.xml",
    config={
        "actionDimension": 2,
        "jointQposOffset": 7,
        "jointQvelOffset": 6,
        "policyJointOrder": [0, 1],
        "motorJointOrder": [0, 1],
        "defaultJointPositions": [0, 0],
        "actionScale": 1,
        "kp": [10, 20],
        "kd": [0.5, 0.8],
        "effortLimit": [5, 7],
    },
)


negate = Model("assets/negate.onnx")


def create_controller(sim):
    return PolicyController(
        robot,
        target=(
            concat([negate(robot.joint_position().at(0)), robot.projected_gravity().at(2)])
            + constant([0.2, -0.3])
        ).action(),
    )
