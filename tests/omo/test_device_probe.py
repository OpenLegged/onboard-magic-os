"""Read-only editor probes against a graph with no output or service-call methods."""
from __future__ import annotations

import itertools
import json
import os
import subprocess
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from omo._errors import AdapterError, ManifestError
from omo.real import probe
from tests.omo.conftest import EXAMPLE
from tests.omo.test_manage import Managed
from tests.omo.test_real_graph import Graph, peer

JOINTS = {"topic": "/bench/joints", "node": "/bench/driver", "type": "sensor_msgs/msg/JointState"}
IMU = {**JOINTS, "topic": "/bench/imu", "type": "sensor_msgs/msg/Imu"}


def draft(action="check"):
    return {
        "action": action,
        "profile": yaml.safe_load((EXAMPLE / "config/sim2real.yaml").read_text()),
        "preset": yaml.safe_load((EXAMPLE / "arm.preset.yaml").read_text()),
        "control_hz": 50,
    }


@pytest.fixture
def graph(monkeypatch):
    node = Graph()
    node.get_fully_qualified_name = lambda: "/omo_read_only"
    node.get_topic_names_and_types = lambda: [(name, []) for name in node.publishers]
    node.get_subscriptions_info_by_topic = lambda t: node.subscribers if t == "/bench/targets" else []
    node.message = SimpleNamespace(name=["B", "A"], position=[2., 1.], velocity=[0., 0.], effort=[1., 2.])
    node.layouts = {"example_msgs/msg/JointCommand": {"motors": "sequence<vendor/Motor>"},
                    "vendor/msg/Motor": {"q": "double", "dq": "double"}}

    def message_type(kind):
        return SimpleNamespace(get_fields_and_field_types=lambda: node.layouts[kind])

    def spin(*, timeout_sec):
        assert 0 < timeout_sec <= .1
        callback, = node.callbacks.values()
        callback(node.message)

    @contextmanager
    def read(version, *, sampling=False):
        assert version == 2
        try:
            yield node, spin
        finally:
            node.destroy_node()

    monkeypatch.setattr(probe, "_reader", read)
    monkeypatch.setattr(probe, "message_types", lambda _: (message_type, None))
    monkeypatch.setattr(probe, "ros_qos", lambda qos, **_: SimpleNamespace(**qos))
    return node


def test_paired_browser_and_omo_share_probe_reports(graph, monkeypatch):
    clock = SimpleNamespace(time=lambda: 1700000000, monotonic=itertools.count(0, .125).__next__)
    monkeypatch.setattr(probe, "time", clock)
    check = draft("inspect")
    check["profile"] = {"io": {"inputs": {"feedback": JOINTS}}}
    queries = [
        {"action": "graph"}, {"action": "sample", **JOINTS},
        {"action": "schema", "topic": "/bench/targets", "type": "example_msgs/msg/JointCommand"},
        check,
    ]
    actual = {q["action"]: probe.probe(q, "demo", 2) for q in queries}
    fixture = Path(__file__).parents[1] / "fixtures/omo-probe-v1.json"
    assert actual == json.loads(fixture.read_text())
    checkout = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(checkout) if checkout else fixture.parents[3] / "BotLab"
    golden = engine / "src/domain/hil/golden" / fixture.name
    if golden.exists() or checkout or os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
        assert json.loads(golden.read_text()) == actual


def test_ros2_reader_uses_only_graph_and_always_closes(monkeypatch):
    entries = []
    node = Graph()
    node.get_fully_qualified_name = lambda: "/omo_read_only"
    node.get_topic_names_and_types = lambda: []
    ros = SimpleNamespace(
        init=lambda args: entries.append(args),
        create_node=lambda name, **kwargs: entries.append(kwargs) or node,
        spin_once=lambda n, timeout_sec: entries.append(timeout_sec),
        ok=lambda: True, shutdown=lambda: entries.append("shutdown"),
    )
    monkeypatch.setattr(probe, "require_ros", lambda: ros)
    monkeypatch.setattr(probe, "ros_version", lambda: 2)
    monkeypatch.setattr(probe, "time", SimpleNamespace(time=lambda: 1, monotonic=itertools.count(0, .25).__next__))
    assert probe.probe({"action": "graph"}, "test", 2)["nodes"] == ["/bench/driver"]
    assert entries[0] == []
    assert entries[1] == {"enable_rosout": False, "start_parameter_services": False, "use_global_arguments": False}
    assert entries[-1] == "shutdown" and node.destroyed
    with pytest.raises(AdapterError, match="differs"):
        probe.probe({"action": "graph"}, "test", 1)


def test_graph_includes_command_receivers_and_qos_without_any_profile(graph):
    result = probe.probe({"action": "graph"}, "demo", 2)
    assert result["output_enabled"] is False and result["captured_at"] > 0
    assert result["nodes"] == ["/bench/driver"]
    assert result["topic_count"] == 3
    imu, joints, commands = result["topics"]
    assert imu["publishers"][0]["type"] == IMU["type"]
    assert joints["publishers"][0]["node"] == JOINTS["node"]
    assert commands["publishers"] == []
    assert commands["subscribers"][0]["reliability"] == "reliable"
    assert not graph.callbacks and graph.destroyed
    graph.publishers.update({f"/other{i:02d}": [] for i in range(35)})
    part = probe.probe({"action": "graph", "filter": "OTHER"}, "demo", 2)
    assert part["next_offset"] == len(part["topics"]) == 24
    last = probe.probe({"action": "graph", "filter": "other", "offset": part["next_offset"]}, "demo", 2)
    assert "next_offset" not in last and last["topics"][-1]["topic"] == "/other34"


def test_bare_dds_inputs_remain_distinct_from_named_ros_publishers(graph):
    marker = "_CREATED_BY_BARE_DDS_APP_"
    graph.publishers[JOINTS["topic"]] = [peer(marker, JOINTS["type"], node_namespace=marker)]
    result = probe.probe({"action": "graph", "filter": "joints"}, "demo", 2)
    publisher, = result["topics"][0]["publishers"]
    assert publisher["node"] is None and publisher["source"] == "bare_dds"
    query = draft("inspect")
    query["profile"] = {"io": {"inputs": {"joints": {
        "topic": JOINTS["topic"], "type": JOINTS["type"], "source": "bare_dds",
    }}}}
    report = probe.probe(query, "demo", 2)
    assert not report["differences"] and report["endpoints"][0]["source"] == "bare_dds"
    assert report["output_enabled"] is False and not graph.callbacks
    with pytest.raises(AdapterError, match="named ROS publisher"):
        probe.probe({"action": "sample", **JOINTS, "node": "/" + marker}, "demo", 2)
    with pytest.raises(AdapterError, match="Publisher node"):
        probe.probe({"action": "sample", **JOINTS}, "demo", 2)
    assert not graph.callbacks


def test_schema_must_exist_on_live_graph_and_never_subscribes(graph):
    query = {"action": "schema", "topic": "/bench/targets", "type": "example_msgs/msg/JointCommand"}
    assert probe.probe(query, "demo", 2)["layouts"] == graph.layouts
    with pytest.raises(AdapterError, match="not currently"):
        probe.probe({**query, "type": "another/msg/Type"}, "demo", 2)
    assert graph.destroyed and not graph.callbacks


def test_sample_only_returns_feedback_and_flags_incomplete_joints(graph):
    query = {"action": "sample", **JOINTS}
    graph.message.private = "do not include"
    report = probe.probe(query, "demo", 2)
    assert report["count"] == 5 and not report["issues"]
    assert report["latest"]["name"] == ["B", "A"] and "private" not in report["latest"]
    assert report["output_enabled"] is False
    graph.message.effort = []
    assert "effort" in probe.probe(query, "demo", 2)["issues"][0]


def test_imu_sample_preserves_axes_and_reports_missing_covariance_signal(graph):
    xyz = SimpleNamespace(x=0., y=0., z=0.)
    graph.message = SimpleNamespace(
        orientation=SimpleNamespace(x=0., y=0., z=0., w=1.), angular_velocity=xyz, linear_acceleration=xyz,
        orientation_covariance=[-1.], angular_velocity_covariance=[0.], linear_acceleration_covariance=[0.],
    )
    report = probe.probe({"action": "sample", **IMU}, "demo", 2)
    assert report["latest"]["orientation"] == {"w": 1., "x": 0., "y": 0., "z": 0.}
    assert "orientation" in report["issues"][0]


def test_sample_refuses_changed_or_ambiguous_source(graph):
    query = {"action": "sample", **JOINTS}
    with pytest.raises(AdapterError, match="changed"):
        probe.probe({**query, "node": "/other"}, "demo", 2)
    graph.publishers[JOINTS["topic"]].append(peer("other", JOINTS["type"]))
    with pytest.raises(AdapterError, match="exactly one"):
        probe.probe(query, "demo", 2)
    assert not graph.callbacks and graph.destroyed


def test_refuses_source_change_during_sampling_and_nonfinite_feedback(graph):
    query = {"action": "sample", **JOINTS}
    graph.message.velocity = [float("nan"), 1.]
    with pytest.raises(AdapterError, match="non-finite"):
        probe.probe(query, "demo", 2)
    graph.message.velocity = [1., 1.]
    peers = iter([graph.publishers[JOINTS["topic"]], [peer("new_driver", JOINTS["type"])]])
    graph.get_publishers_info_by_topic = lambda _: next(peers)
    with pytest.raises(AdapterError, match="changed"):
        probe.probe(query, "demo", 2)


def test_draft_check_is_same_compiler_without_loading_a_project_or_disclosing_commands():
    query = draft()
    query["profile"]["lifecycle"]["on_start"] = [{"command": ["should-not-run"]}]
    report = probe.probe(query, "demo", None)
    assert report["ready"] and not report["graph_checked"]
    assert report["scope"] == "draft_io_without_model" and not report["output_enabled"]
    assert "should-not-run" not in json.dumps(report)
    assert "device_id" in probe.probe(query, "different", None)["differences"][0]
    query["profile"]["io"]["command_hz"] = 49
    with pytest.raises(ManifestError, match="at least control_hz"):
        probe.probe(query, "demo", None)
    query["profile"] = {"io": {"inputs": {"feedback": JOINTS}}}
    assert set(probe.probe(query, "demo", None)["pending"]) == {"io.outputs", "calibration"}


def test_inspect_matches_live_graph_and_detects_conflicting_writer_without_subscribing(graph):
    query = draft("inspect")
    graph.layouts = {
        "std_msgs/msg/Header": {"stamp": "builtin_interfaces/Time"},
        "example_msgs/msg/JointCommand": {
            "header": "std_msgs/Header", "sequence": "uint32", "name": "sequence<string>",
            **dict.fromkeys(("position", "velocity", "effort", "stiffness", "damping"), "double[]"),
        },
    }
    report = probe.probe(query, "demo", 2)
    assert report["graph_checked"] and report["differences"] == []
    graph.publishers["/bench/targets"] = [peer("other", "example_msgs/msg/JointCommand")]
    report = probe.probe(query, "demo", 2)
    assert "existing writer" in report["differences"][0]
    assert not graph.callbacks and graph.destroyed


def test_inspect_validates_nested_output_paths_from_the_receivers_installed_type(graph):
    query = draft("inspect")
    spec = query["profile"]["io"]["outputs"]["motors"]
    del spec["units"]
    spec["fields"] = {"joints": {"items": "motors", "position": "q", "velocity": "dq"}}
    assert not probe.probe(query, "demo", 2)["differences"]
    spec["fields"]["joints"]["velocity"] = "wrong"
    assert probe.probe(query, "demo", 2)["differences"] == [
        "io.outputs.motors.fields.velocity: no such field: wrong",
    ]
    graph.layouts.clear()
    assert "missing ROS definition" in probe.probe(query, "demo", 2)["differences"][0]
    assert not graph.callbacks


def test_inspect_validates_input_paths_but_does_not_import_an_unobserved_type(graph):
    query = draft("inspect")
    kind = "vendor/msg/JointFeedback"
    query["profile"] = {"io": {"inputs": {"feedback": {
        **JOINTS, "type": kind, "fields": {"name": "name", "position": "q", "velocity": "dq", "effort": "tau"},
    }}}}
    differences = probe.probe(query, "demo", 2)["differences"]
    assert len(differences) == 1 and "type" in differences[0]
    graph.publishers[JOINTS["topic"]] = [peer("driver", kind)]
    graph.layouts[kind] = {"name": "sequence<string>", "q": "float32[]", "dq": "float32[]"}
    assert probe.probe(query, "demo", 2)["differences"] == [
        "io.inputs.feedback.fields.effort: no such field: tau",
    ]


@pytest.mark.parametrize("query", [
    None, {}, {"action": "run"}, {"action": "graph", "offset": True},
    {"action": "graph", "command": ["test"]}, {"action": "sample", **JOINTS, "topic": "../bad"},
    {"action": "sample", **JOINTS, "type": "sensor_msgs/msg/Image"},
    {"action": "schema", "type": "pkg/srv/Test", "topic": "/bench/joints"},
    {"action": "check", "profile": {}, "preset": {}, "control_hz": True},
])
def test_rejects_unsupported_queries_before_loading_ros(query):
    with pytest.raises(AdapterError):
        probe.run_probe(query, env={}, device="demo", version=2)


def test_limits_and_failure_do_not_expose_process_output(monkeypatch):
    with pytest.raises(AdapterError, match="requires ROS"):
        probe.run_probe({"action": "graph"}, env={}, device="demo", version=None)
    q = draft()
    q["profile"]["extra"] = "x" * (256 * 1024)
    with pytest.raises(AdapterError, match="256 KiB"):
        probe.run_probe(q, env={}, device="demo", version=2)

    def timed_out(args, **kw):
        assert kw["timeout"] > 0 and kw["stderr"] == subprocess.DEVNULL and not kw.get("shell")
        raise subprocess.TimeoutExpired(args, 12)

    monkeypatch.setattr(probe.subprocess, "run", timed_out)
    with pytest.raises(AdapterError, match="timed out"):
        probe.run_probe({"action": "graph"}, env={}, device="demo", version=2)


def test_real_management_round_trip_only_paired_and_idle(tmp_path, monkeypatch):
    page = Managed(tmp_path, device="demo", channel=object())
    try:
        page.connect()
        assert "robot_probe" not in page.ask("status")["capabilities"]
        assert "paired" in page.ask("robot.probe", query=draft())["error"]
        monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
        assert page.ask("status")["capabilities"]["robot_probe"] == 1
        result = page.ask("robot.probe", query=draft())
        assert result["ok"] and result["probe"]["ready"] and not result["probe"]["output_enabled"]
        assert "ROS" in page.ask("robot.probe", query={"action": "graph"})["error"]
        assert not page.ask("robot.probe", query=draft(), command="unexpected")["ok"]
        with monkeypatch.context() as patch:
            patch.setattr(page.keeper, "_monitor", object())
            assert "idle" in page.ask("robot.probe", query=draft())["error"]
        assert page.ask("status")["run"] is None and page.ask("projects.list")["projects"] == []
    finally:
        page.close()
