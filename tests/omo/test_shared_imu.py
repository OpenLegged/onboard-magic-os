"""One physical feedback packet, two standard RobotState inputs."""
import importlib.util
import shutil
import subprocess
import sys
import sysconfig
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from omo._errors import AdapterError, ManifestError
from omo.adapter import load_manifest
from omo.real import describe, inspect_graph, reader
from omo.real.ros_port import RosPort
from omo.real.samples import map_recording
from omo.real.stream import _feedback_config
from tests.omo.conftest import EXAMPLE, ROOT, profile_path
from tests.omo.test_bare_dds import MARK, bare
from tests.omo.test_real_graph import peer
from tests.omo.test_ros_port import ros as ros


@pytest.fixture
def project(tmp_path):
    folder = shutil.copytree(EXAMPLE, tmp_path / "arm")
    shutil.copyfile(ROOT / "docs/config/sim2real-shared.yaml", profile_path(folder))
    return folder


def packet(n):
    return dict(motor_state=[dict(q=q, dq=0., tau_est=1.) for q in (n, -n)],
                imu_state=dict(quaternion=[1., 0., 0., 0.], gyroscope=[n, 0., 0.],
                               accelerometer=[0., 0., 9.8]))


@pytest.fixture(params=["node", "bare_dds"])
def lowstate_source(request, ros, project):
    kind = "unitree_go/msg/LowState"
    if request.param == "bare_dds":
        path = profile_path(project)
        doc = yaml.safe_load(path.read_text())
        for spec in doc["io"]["inputs"].values():
            bare(spec)
        path.write_text(yaml.safe_dump(doc))
        publisher = peer(MARK, kind, node_namespace=MARK)
    else:
        publisher = peer("driver", kind)
    ros.publishers["/lowstate"] = [publisher]


@pytest.mark.usefixtures("lowstate_source")
def test_shared_read(ros, project):
    profile = load_manifest(project)
    assert profile.input_roles == ("joint_state", "imu")
    assert [ep["name"] for ep in describe(profile)["endpoints"]] == ["/lowstate"]
    assert "shared_imu" not in describe(profile, joints_only=True)["endpoints"][0]
    ros.create_subscription = Mock(side_effect=lambda msg, name, cb, qos: ros.callbacks.__setitem__(name, cb))
    ros.pause = True
    with RosPort(profile, "demo") as port:
        ros.create_subscription.assert_called_once()
        for n in (1, 2):
            ros.callbacks["/lowstate"](packet(n))
            state = port.read().state
            assert state.sequence == n
            assert state.joints[0].position == state.imu.angular_velocity[0] == n
            assert state.imu.orientation == (1., 0., 0., 0.)
            assert port.input_times.topics == (("/lowstate", state.stamp, state.stamp, n),)
            latest, raw = port._snapshot()
            assert latest["imu"][:2] == latest["joint_state"][:2]
            assert latest["imu"][3] == latest["joint_state"][3] == n
            assert raw["imu"] is raw["sources"]["inputs.motors"]
            assert raw["received_by_role_s"] == dict.fromkeys(profile.input_roles, state.stamp)
            assert "imu" not in port._snapshot(joints_only=True)[1]
    assert not ros.calls


@pytest.mark.parametrize("change", [
    {"node": "/other"}, {"type": "other/msg/State"}, {"qos": {"depth": 2}},
    {"qos": {"reliability": "reliable"}}, {"qos": {"durability": "transient_local"}},
])
def test_conflicts(project, change):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["io"]["inputs"]["imu"].update(change)
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match="conflicting shared topic"):
        load_manifest(project)


@pytest.mark.parametrize("aliases, change", [
    (("motors",), {}), (("imu",), {}),
    (("motors", "imu"), {"type": "other/msg/State"}),
    (("motors", "imu"), {"qos": {"depth": 2}}),
])
def test_shared_dds_conflicts(project, aliases, change):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    inputs = doc["io"]["inputs"]
    for alias in aliases:
        bare(inputs[alias])
    inputs["imu"].update(change)
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match="conflicting shared topic"):
        load_manifest(project)


@pytest.fixture(scope="module")
def native(tmp_path_factory):
    compiler = shutil.which("c++")
    if not compiler or sys.platform not in ("linux", "darwin"):
        pytest.skip("requires a POSIX C++17 compiler")
    module = tmp_path_factory.mktemp("feedback") / ("_shared_feedback" + sysconfig.get_config_var("EXT_SUFFIX"))
    flags = ["-bundle", "-undefined", "dynamic_lookup"] if sys.platform == "darwin" else ["-shared"]
    if sys.platform == "darwin":
        sdk = subprocess.check_output(["xcrun", "--show-sdk-path"], text=True).strip()
        flags.extend(["-isystem", sdk + "/usr/include/c++/v1"])
    subprocess.run([
        compiler, "-std=c++17", "-Wall", "-Wextra", "-fPIC", *flags,
        "-I", sysconfig.get_path("include"), "-I", sysconfig.get_path("platinclude"),
        "-I", str(ROOT / "src/omo/native"), str(ROOT / "tests/omo/shared_feedback_fixture.cpp"), "-o", str(module),
    ], check=True, timeout=60)
    spec = importlib.util.spec_from_file_location("_shared_feedback", module)
    probe = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(probe)
    return probe.run


SCHEMA = (
    ("motor_state", "Motor", 2, tuple((k, "float64", None, None) for k in ("q", "dq", "tau_est"))),
    ("imu_state", "Imu", None, (("quaternion", "float64", 4, None), ("gyroscope", "float64", 3, None),
                                ("accelerometer", "float64", 3, None))),
    ("cycle", "float64", None, None),
)


def config(project):
    port = RosPort(load_manifest(project), "demo")
    port._inputs = port.endpoints
    port._subscriptions = {"inputs.motors": 0}
    cfg = _feedback_config(port)
    assert cfg["imu_index"] is None and len(cfg["sources"]) == 1
    cfg["io"]["joint_command"] = {"fields": {}}
    return cfg


@pytest.mark.parametrize("monitor", [True, False])
def test_native_shared_generation(native, project, monitor):
    cfg = config(project)
    cfg["sources"][0][1]["shared_imu"]["fields"]["publish_stamp"] = "cycle"
    events = [(0, dict(packet(n), cycle=t)) for n, t in [(1, 1), (9, 1), (2, 2)]]
    samples = native(SCHEMA, cfg, events, monitor)
    assert samples[0] == samples[1]
    for seq, (joint, imu) in enumerate(samples[::2], 1):
        assert joint[:2] == imu[:2] and joint[3] == imu[3] == seq
        assert joint[2]["position"][0] == imu[2]["imu_state"]["gyroscope"][0] == seq
        assert joint[2]["_input_times"] == (("/lowstate", joint[0], joint[0], seq),)


@pytest.mark.usefixtures("lowstate_source")
def test_inspect_replay_rejects_mixed_packet(ros, project):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["calibration"] = yaml.safe_load(profile_path(EXAMPLE).read_text())["calibration"]
    doc["io"]["clocks"] = {"joint_state": "ros", "imu": "ros"}
    for spec in doc["io"]["inputs"].values():
        spec["fields"]["stamp"] = "cycle"
    path.write_text(yaml.safe_dump(doc))
    profile = load_manifest(project)
    report = describe(profile)
    ros.create_subscription = Mock(side_effect=lambda msg, name, cb, qos: ros.callbacks.__setitem__(name, cb))
    inspect_graph(ros, report)
    spin = SimpleNamespace(spin_once=lambda *a, **kw: ros.callbacks["/lowstate"](dict(packet(1), cycle=1.)))
    reader._sample(ros, spin, report, 1, 1.)
    ros.create_subscription.assert_called_once()
    assert not report["differences"]
    assert report["quality"]["imu"]["complete"]
    assert list(report["quality"]["sources"]) == ["inputs.motors"]
    report.update(device_id="demo", action="inspect")
    assert map_recording(profile, "demo", report)[0].imu.angular_velocity[0] == 1
    report["samples"][0]["imu"] = dict(packet(2), cycle=1.)
    with pytest.raises(AdapterError, match="inconsistent shared IMU"):
        map_recording(profile, "demo", report)


def test_native_waiting_for_peer_preserves_imu(native, project):
    cfg = config(project)
    source = cfg["sources"][0][1]
    fields = source["bindings"]["motors"]["fields"]
    fields["meas_stamp"] = "measured"
    other = dict(role="inputs.other", topic="/other", bindings={"other": dict(
        fields={"items": "motor_state", "effort": fields.pop("effort"), "meas_stamp": "measured"},
        joints=["joint0", "joint1"], units={"effort": "Nm"})})
    cfg["sources"].append((1, other))
    schema = (*SCHEMA, ("measured", "time", None, (("sec", "uint32", None, None), ("nanosec", "uint32", None, None))))
    events = [(i, dict(packet(n), measured=dict(sec=n, nanosec=0))) for i, n in
              ((0, 1), (1, 1), (0, 2), (0, 3), (1, 3))]
    samples = native(schema, cfg, events, True)
    assert samples[0] is None
    assert samples[1] == samples[2] == samples[3]
    for joint, imu in samples[1:]:
        assert joint[2]["position"][0] == imu[2]["imu_state"]["gyroscope"][0]
    assert samples[-1][1][3] == 3


def test_native_shared_imu_keeps_validation(native, project):
    cfg = config(project)
    bad = packet(1)
    bad["imu_state"]["quaternion"] = [0.] * 4
    with pytest.raises(RuntimeError, match="invalid IMU quaternion"):
        native(SCHEMA, cfg, [(0, bad)], False)


def test_named_feedback_stays_mapped_and_output_collision_fails(project):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    io = doc["io"]
    io["inputs"]["motors"]["fields"].update(name="name", stamp="cycle")
    io["inputs"]["imu"]["qos"] = {"depth": 1}
    path.write_text(yaml.safe_dump(doc))
    assert describe(load_manifest(project))["endpoints"][0]["shared_imu"]
    io["outputs"] = {"cmd": dict(node="/bench/driver", topic="/lowstate", type="sensor_msgs/msg/JointState",
                                 fields={"name": "name", "position": "position"})}
    io["command_hz"] = 200
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match="same endpoint"):
        load_manifest(project)
