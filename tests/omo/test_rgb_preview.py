"""Contract with the pinned native host and the independent HIL preview reader."""

import numpy as np
from botlab import open_headless

from tests.omo.conftest import write_arm_project

CONTROLLER = """from botlab import Controller, Robot, Sensor, project
import numpy as np

project("Two cameras", control_hz=50, physics_hz=200)
robot = Robot("robot.xml", config={config!r})
left = Sensor(robot, preset="camera.preset.yaml", name="left")
right = Sensor(robot, preset="camera.preset.yaml", name="right")


class Preview(Controller):
    index = 0

    def step(self, observation, frame):
        self.index += 1
        if self.index == 1:
            right.preview_rgb([0.75] * (8 * 8 * 3))
        pixels = np.full((8, 8, 3), self.index / 64, dtype=np.float32)
        left.preview_rgb(pixels if self.index < 64 else None)
        pixels.fill(0)
        return [0.0, 0.0]


def create_controller(sim):
    return Preview(robot)
"""


def test_native_previews_replace_independently_and_reset(tmp_path):
    folder = write_arm_project(tmp_path / "project", controller=CONTROLLER)
    (folder / "camera.preset.yaml").write_text("""kind: sensor
targetKind: body
target: root
outputMode: rgb
width: 8
height: 8
fov: 65
near: 0.03
far: 12
cameraOffsetFrame: body
cameraOffset: [0.18, 0, 0.12]
cameraRotationMode: xyaxes
cameraXyaxes: [0, -1, 0, 0, 0, 1]
""")
    with open_headless(folder) as run:
        for step in range(1, 64):
            run.step()
            frame = run.latest_rgb_preview("left")
            assert frame.shape == (8, 8, 3)
            assert np.all(frame == step / 64)
            frame.fill(0)
            assert np.all(run.latest_rgb_preview("left") == step / 64)
            assert np.all(run.latest_rgb_preview("right") == 0.75)
        run.step()
        assert run.latest_rgb_preview("left") is None
        assert np.all(run.latest_rgb_preview("right") == 0.75)
        run.reset()
        assert run.latest_rgb_preview("right") is None


def test_preview_reader_pulls_latest_without_buffering(tmp_path):
    from omo.preview import read, serve

    class Session:
        calls = 0
        frame = None

        def latest_rgb_preview(self, sensor):
            self.calls += 1
            return self.frame if sensor == "left" else None

    session = Session()
    with serve(tmp_path, session):
        for i in range(256):
            session.frame = np.full((1, 1, 3), i / 255)
        assert not session.calls
        assert read(tmp_path, "left") == {"height": 1, "width": 1, "rgb": "////"}
        assert read(tmp_path, "right") == {"rgb": None}
        session.frame = None
        assert read(tmp_path, "left") == {"rgb": None}
    assert read(tmp_path, "left") == {"rgb": None}
