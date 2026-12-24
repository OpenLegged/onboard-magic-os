"""Run a hardware-only sensor through an isolated worker without ROS or an actuator port."""
from dataclasses import replace

import pytest
import yaml

from omo import _clock as time
from omo._errors import AuthorityError
from omo.adapter import load_manifest
from omo.real.worker import open_policy
from tests.omo.conftest import profile_path
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_step_wire import STATE


@pytest.fixture
def pressure(project, rig):
    source = project / "controller.py"
    text = source.read_text().replace("import Robot", "import concat, Robot")
    source.write_text(text.replace("target=constant([0.9, -1.4]).action()",
                                   'target=concat([robot.sensor_data("pressure", size=1), constant([0])]).action()'))
    profile = profile_path(project)
    doc = yaml.safe_load(profile.read_text())
    io = doc["io"]
    del io["inputs"]["imu"], doc["calibration"]["imu"]
    io["clocks"] = {"joints": "ros", "pad": "ros"}
    io["inputs"]["pad"] = dict(sensor="pressure", size=1, field="data", node="/bench/driver",
                               topic="/bench/pad", type="example_msgs/msg/Reading",
                               fields={"stamp": "header.stamp"})
    profile.write_text(yaml.safe_dump(doc))
    guard = rig.guard
    guard.manifest = load_manifest(project).for_live("demo")
    guard.clock = time.monotonic
    return project, guard


def test_hardware_only_sensor_passes_from_sender_to_isolated_policy_without_imu(pressure):
    folder, guard = pressure
    assert guard.manifest.input_roles == ("joint_state",)
    with open_policy(folder, lambda: True, guard) as link:
        state = replace(STATE, inputs=STATE.inputs[:1], imu=None, measurements={"pressure": (.125,)})
        link.request(guard, (state, None, (state.stamp,), .001), guard.clock())
        until = guard.clock() + 2
        while guard.clock() < until:
            frame = link.poll(guard)
            if frame or link.end:
                break
            time.sleep(.001)
        assert frame, link.end
        assert [t.q_des for _, t in frame.targets] == [.125, 0.]


def test_worker_refuses_sensor_layout_disagreement_at_handshake(pressure):
    folder, guard = pressure
    guard.manifest.document["io"]["inputs"]["pad"]["sensor"] = "humidity"
    with pytest.raises(AuthorityError, match="layouts differ"):
        with open_policy(folder, lambda: True, guard):
            pytest.fail("mismatched sensor names reached a live session")
