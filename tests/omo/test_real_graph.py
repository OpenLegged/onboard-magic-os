"""An in-memory ROS graph exposing no client, command or publisher creation methods."""

import json
import sys
from types import SimpleNamespace

import pytest
import yaml

from omo._cli import main
from omo.adapter import load_manifest
from omo.real import describe, inspect_graph, reader
from tests.omo.conftest import (
    ARM_CONTROLLER,
    EXAMPLE,
    ROOT,
    hide_ros,
    profile_path,
    write_arm_project,
)


def peer(name, kind, reliability="BEST_EFFORT", node_namespace="/bench"):
    return SimpleNamespace(
        node_namespace=node_namespace, node_name=name, topic_type=kind,
        qos_profile=SimpleNamespace(
            reliability=SimpleNamespace(name=reliability),
            durability=SimpleNamespace(name="VOLATILE"), depth=0,
        ),
    )


class Graph:
    def __init__(self):
        self.publishers = {
            "/bench/joints": [peer("driver", "sensor_msgs/msg/JointState")],
            "/bench/imu": [peer("driver", "sensor_msgs/msg/Imu")],
            "/bench/targets": [],
        }
        self.subscribers = [peer("driver", "example_msgs/msg/JointCommand", "RELIABLE")]
        self.services = [("/bench/status", ["std_srvs/srv/Trigger"])]
        self.callbacks = {}
        self.destroyed = False

    def get_node_names_and_namespaces(self):
        return [("driver", "/bench")]

    def get_publishers_info_by_topic(self, name):
        return self.publishers[name]

    def get_subscriptions_info_by_topic(self, name):
        assert name == "/bench/targets"
        return self.subscribers

    def get_service_names_and_types_by_node(self, name, namespace):
        assert (name, namespace) == ("driver", "/bench")
        return self.services

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now_ns))

    def create_subscription(self, msg, name, callback, qos):
        assert name in ("/bench/joints", "/bench/imu")
        assert qos.depth == 1
        self.callbacks[name] = callback

    def destroy_node(self):
        self.destroyed = True


def test_graph_matches_topics_services_and_directions():
    report = describe(load_manifest(EXAMPLE))
    assert report["effort_mode"] == "feedforward"
    inspect_graph(Graph(), report)
    assert report["differences"] == []
    assert all(ep["observed"][0]["node"] == "/bench/driver" for ep in report["endpoints"])
    assert not report["output_enabled"]


def test_command_recorder_does_not_replace_or_duplicate_the_configured_driver():
    graph = Graph()
    driver = graph.subscribers[0]
    recorder = peer("recorder", driver.topic_type)
    for receivers, issue in (
        ([recorder, driver], None),
        ([recorder], "no write peer"),
        ([recorder, driver, driver], "ambiguous receiver"),
    ):
        graph.subscribers = receivers
        report = describe(load_manifest(EXAMPLE))
        inspect_graph(graph, report)
        if issue:
            assert issue in " ".join(report["differences"])
        else:
            assert not report["differences"]
            command = next(ep for ep in report["endpoints"] if ep["role"] == "joint_command")
            assert [p["node"] for p in command["observed"]] == ["/bench/recorder", "/bench/driver"]


def test_reports_node_type_qos_service_conflicts_and_ambiguous_input():
    graph = Graph()
    graph.publishers["/bench/joints"] = [peer("driver", "other/msg/A", "RELIABLE")]
    graph.publishers["/bench/imu"].append(peer("driver", "sensor_msgs/msg/Imu", node_namespace="/b"))
    graph.publishers["/bench/targets"] = [peer("other", "example_msgs/msg/JointCommand")]
    graph.subscribers = [peer("driver", "example_msgs/msg/JointCommand", node_namespace="/other")]
    graph.services = []
    report = describe(load_manifest(EXAMPLE))
    inspect_graph(graph, report)
    issues = " ".join(report["differences"])
    for key in ("type other/msg/A", "reliability", "ambiguous", "/bench/other", "no write", "no call"):
        assert key in issues


@pytest.fixture
def fake_ros(monkeypatch):
    hide_ros(monkeypatch)
    monkeypatch.setattr(reader, "open_node", lambda *_: None)
    graph = Graph()
    graph.pairs = json.loads((EXAMPLE / "recording.json").read_text())["samples"]
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(reader, "time", SimpleNamespace(monotonic=lambda: clock.now))

    def spin_once(node, timeout_sec):
        clock.now += timeout_sec
        if node.callbacks and node.pairs:
            pair = node.pairs.pop(0)
            node.now_ns = round(pair["received_s"] * 1e9)
            node.callbacks["/bench/joints"](pair["joint_state"])
            node.callbacks["/bench/imu"](pair["imu"])

    def create_node(name, **options):
        assert name == "omo_read_only"
        assert not any(options.values())
        return graph

    middleware = SimpleNamespace(
        init=lambda **kw: None, create_node=create_node, spin_once=spin_once,
        ok=lambda: True, shutdown=lambda: None,
    )
    monkeypatch.setattr(reader, "require_ros", lambda: middleware)
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        DurabilityPolicy={"VOLATILE": 0}, QoSProfile=SimpleNamespace,
        ReliabilityPolicy={"BEST_EFFORT": 0},
    ))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.convert",
                        SimpleNamespace(message_to_ordereddict=lambda v: v))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities",
                        SimpleNamespace(get_message=lambda v: v))
    return graph


def test_inspect_without_samples_does_not_create_subscriptions(fake_ros, capsys):
    assert main(["adapter", "inspect", str(EXAMPLE), "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert fake_ros.destroyed and not fake_ros.callbacks
    assert "samples" not in report


def test_cli_samples_only_inputs_and_round_trips_through_replay(fake_ros, capsys, tmp_path):
    options = ["--device-id", "demo", "--json"]
    args = ["adapter", "inspect", str(EXAMPLE), "--samples", "1", *options]
    assert main(args) == 0
    assert fake_ros.destroyed
    assert set(fake_ros.callbacks) == {"/bench/joints", "/bench/imu"}
    output = capsys.readouterr().out
    report = json.loads(output)
    assert len(report["states"]) == 1
    assert report["calibration_version"] == "1"
    assert not report["output_enabled"]
    output_file = tmp_path / "record.json"
    output_file.write_text(output)
    assert main(["adapter", "replay", str(EXAMPLE), str(output_file), *options]) == 0
    assert json.loads(capsys.readouterr().out)["states"] == report["states"]


def test_no_subscription_to_ambiguous_inputs(fake_ros, capsys):
    fake_ros.publishers["/bench/imu"].append(peer("other", "sensor_msgs/msg/Imu"))
    assert main(["adapter", "inspect", str(EXAMPLE), "--samples", "1", "--device-id", "demo"]) == 2
    assert "cannot bind reader" in capsys.readouterr().out
    assert fake_ros.destroyed and not fake_ros.callbacks


def test_timeout_does_not_report_full_capture(fake_ros, capsys):
    assert main(["adapter", "inspect", str(EXAMPLE), "--samples", "4", "--device-id", "demo"]) == 2
    assert "received 2 of 4" in capsys.readouterr().out


@pytest.mark.parametrize("raw", [False, True])
def test_raw_summary_for_pending_or_skipped_calibration(fake_ros, capsys, tmp_path, raw):
    doc = load_manifest(EXAMPLE).document
    if not raw:
        doc["calibration"] = None
    profile_path(tmp_path).write_text(yaml.safe_dump(doc))
    options = ["--raw"] if raw else []
    assert main(["adapter", "inspect", str(tmp_path), "--device-id", "demo",
                 "--samples", "1", "--json", *options]) == 0
    report = json.loads(capsys.readouterr().out)
    summary = report["quality"]
    assert summary["calibrated"] is False and "states" not in report
    assert "calibration_version" not in report
    assert summary["pairs"] == 1 and summary["issues"] == []
    assert summary["joint_state"]["joint_count"] == 2
    assert summary["imu"]["complete"] is True
    assert summary["imu"]["hz"] is None
    assert summary["imu"]["age_ms"] == pytest.approx(3.0)
    assert summary["joint_state"]["max_age_ms"] == pytest.approx(4.0)


@pytest.mark.parametrize("max_age", [0, .1])
def test_raw_nested_joint_health_and_imu_issues_are_aggregated_without_raw_names(max_age):
    from omo.real.quality import quality

    pairs = json.loads((EXAMPLE / "recording.json").read_text())["samples"]
    for pair in pairs:
        pair["received_by_role_s"] = dict.fromkeys(("imu", "joint_state"), pair["received_s"])
        pair["joint_state"] = {
            "header": {"meas_stamp": pair["joint_state"]["header"]["stamp"]},
            "joints": [{"name": f"private_joint_{i}"} for i in range(22)],
        }
    pairs[0]["imu"]["header"]["stamp"]["sec"] = 0
    pairs[0]["imu"].pop("angular_velocity")
    pairs[1]["joint_state"]["header"]["meas_stamp"]["sec"] += 1
    report = {"samples": pairs, "endpoints": []}
    summary = quality(report, {"joint_state": (4, 0., 0.03), "imu": (2, 0., 0.02)},
                      {"max_age_s": max_age})
    assert summary["joint_state"]["joint_count"] == 22
    assert summary["joint_state"]["hz"] == pytest.approx(100)
    assert summary["imu"]["hz"] == pytest.approx(50)
    assert summary["imu"]["complete"] is False
    issues = " ".join(summary["issues"])
    assert "future timestamp" in issues
    assert ("exceeds max_age_s" in issues) == (max_age > 0)
    assert summary["imu"]["max_age_ms"] > 100
    assert "private_joint" not in json.dumps(summary)


@pytest.mark.parametrize("invalid", [False, -1, float("nan"), float("inf")])
def test_invalid_observation_age_is_not_a_disabled_limit(invalid):
    from omo.real.quality import quality

    reception = dict.fromkeys(("imu", "joint_state"), (0, 0., 0.))
    report = quality({"samples": [], "endpoints": []}, reception, {"max_age_s": invalid})
    assert "max_age_s" in report["issues"][0]


@pytest.mark.parametrize("missing_measurement_stamp", [False, True])
def test_nested_inspection_to_onnx_and_imu_replay_with_no_live_bus(
    fake_ros, capsys, tmp_path, monkeypatch, missing_measurement_stamp
):
    """Inspect captures raw nested rows. Replay consumes that exact file offline."""
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    doc = load_manifest(EXAMPLE).document
    spec = doc["io"]["joint_state"]
    spec["type"] = "example_msgs/msg/JointArray"
    spec["fields"].update(items="joints", stamp="header.meas_stamp")
    source = ARM_CONTROLLER.replace("import Robot", "import Model, concat, Robot").replace(
        "constant({target!r}).action()",
        'concat([Model("negate.onnx")(robot.joint_position().at(0)), '
        'robot.base_angular_velocity().at(1)]).action()',
    )
    project = write_arm_project(tmp_path / "project", floating=True, controller=source)
    (project / "negate.onnx").write_bytes((ROOT / "tests/assets/negate.onnx").read_bytes())
    profile = profile_path(project)
    profile.write_text(yaml.safe_dump(doc))
    fake_ros.publishers["/bench/joints"][0].topic_type = spec["type"]
    for i, pair in enumerate(fake_ros.pairs):
        msg = pair["joint_state"]
        measurement = {"sec": 0, "nanosec": 0} if missing_measurement_stamp else msg["header"]["stamp"]
        pair["joint_state"] = {
            "header": {"meas_stamp": measurement, "stamp": pair["received_s"] - 0.001},
            "joints": [{k: msg[k][n] for k in ("name", "position", "velocity", "effort")}
                       for n in range(len(msg["name"]))],
        }
        pair["imu"]["angular_velocity"]["y"] = 0.25 + i / 10

    args = ["--json", "--device-id", "demo"]
    code = main(["adapter", "inspect", str(profile), "--samples", "2", "--raw", *args])
    captured = capsys.readouterr().out
    report = json.loads(captured)
    assert "states" not in report and fake_ros.destroyed
    assert code == (2 if missing_measurement_stamp else 0)
    quality = report["quality"]["joint_state"]
    assert quality["stamp_field"] == "header.meas_stamp"
    assert quality["invalid_stamps"] == (2 if missing_measurement_stamp else 0)
    capture = tmp_path / "inspect.json"
    capture.write_text(captured)
    monkeypatch.setattr(reader, "require_ros", lambda: pytest.fail("unexpected live ROS access"))

    replay = ["adapter", "replay", str(profile), str(capture), *args, "--compute"]
    assert main(replay) == code
    result = json.loads(capsys.readouterr().out)
    assert result["output_enabled"] is False
    if missing_measurement_stamp:
        assert "joint_state.header.meas_stamp" in result["differences"][0]
        assert "proposals" not in result and "states" not in result
        # A nonzero publication stamp cannot substitute for measurement time.
        spec["fields"]["stamp"] = "header.stamp"
        profile.write_text(yaml.safe_dump(doc))
        assert main(replay) == 2
        assert "recorded fields differ" in capsys.readouterr().out
        report["endpoints"][0]["fields"] = None
        capture.write_text(json.dumps(report))
        assert main(replay) == 2
        assert "recorded timestamp source header.meas_stamp changed" in capsys.readouterr().out
        return
    assert len(result["proposals"]) == 2
    for i, proposal in enumerate(result["proposals"]):
        assert proposal["observations"]["pd-joint-position"] == pytest.approx([0.1 + i * 0.002, 0.3])
        expected = [-0.1 - i * 0.002, 0.25 + i * 0.1]
        assert proposal["action"] == pytest.approx(expected)
        assert [proposal["targets"][name]["q_des"] for name in ("joint0", "joint1")] == pytest.approx(expected)
    report["endpoints"][0]["observed"][0]["node"] = "/unrelated/device"
    capture.write_text(json.dumps(report))
    assert main(replay) == 2
    assert "recorded ROS source differs" in capsys.readouterr().out
