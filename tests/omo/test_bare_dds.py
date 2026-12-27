"""Read-only ROS 2 sources, with no ROS installation or hardware."""
import shutil

import pytest
import yaml

from omo._errors import AdapterError, ManifestError
from omo.adapter import load_manifest
from omo.real import describe, inspect_graph, reader
from omo.real.damping import require_damping
from omo.real.ros_port import RosPort, _match, require_output
from omo.real.samples import _check_capture
from tests.omo.conftest import EXAMPLE, ROOT, profile_path
from tests.omo.test_real_graph import Graph, peer
from tests.omo.test_real_graph import fake_ros as fake_ros
from tests.omo.test_ros_port import ros as ros

MARK = "_CREATED_BY_BARE_DDS_APP_"
TOPIC = "/bench/joints"
TYPE = "sensor_msgs/msg/JointState"


def bare(spec):
    spec.pop("node")
    spec["source"] = "bare_dds"


@pytest.fixture
def project(tmp_path):
    path = shutil.copytree(EXAMPLE, tmp_path / "arm")
    doc = yaml.safe_load(profile_path(path).read_text())
    bare(doc["io"]["inputs"]["joints"])
    profile_path(path).write_text(yaml.safe_dump(doc))
    return path


def test_capture_and_replay_source(project, fake_ros):
    manifest = load_manifest(project)
    report = dict(describe(manifest), action="inspect")
    fake_ros.publishers[TOPIC] = [peer(MARK, TYPE, node_namespace=MARK)]
    reader.read_ros(report, samples=1, timeout=1)
    assert not report["differences"] and len(report["samples"]) == 1
    ep = report["endpoints"][0]
    assert ep["node"] is None and ep["source"] == "bare_dds"
    io = manifest.document["io"]
    _check_capture(report, io, manifest.input_roles)
    ep["observed"][0].pop("source")
    with pytest.raises(AdapterError, match="recorded ROS source"):
        _check_capture(report, io, manifest.input_roles)


def test_monitor_rechecks_and_never_authorizes_output(project, ros):
    manifest = load_manifest(project)
    ros.publishers[TOPIC] = [peer(MARK, TYPE, node_namespace=MARK)]
    with RosPort(manifest, "demo") as port:
        assert port.read().state.imu
        ros.publishers[TOPIC] = [peer("driver", TYPE)]
        with pytest.raises(AdapterError, match="node differs"):
            port.read()
    for check in (require_output, require_damping):
        with pytest.raises(AdapterError, match="read-only"):
            check(manifest, "demo")
    assert not ros.calls


@pytest.mark.parametrize("defect", ["missing", "multiple", "normal", "name", "namespace", "unknown",
                                    "type", "qos", "durability", "ros1", "named_expected"])
def test_graph_and_runtime_agree(project, defect):
    graph = Graph()
    p = peer(MARK, TYPE, node_namespace=MARK)
    peers = graph.publishers[TOPIC] = [p]
    if defect == "missing":
        peers.clear()
    elif defect == "multiple":
        peers.append(peer("driver", TYPE))
    elif defect == "normal":
        peers[0] = peer("device_manager_node", TYPE, node_namespace="/")
    elif defect == "name":
        p.node_name = "driver"
    elif defect == "namespace":
        p.node_namespace = "/"
    elif defect == "unknown":
        p.node_name, p.node_namespace = "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_"
    elif defect == "type":
        p.topic_type = "other/msg/State"
    elif defect == "qos":
        p.qos_profile.reliability.name = "RELIABLE"
    elif defect == "durability":
        p.qos_profile.durability.name = "UNKNOWN"
    elif defect == "ros1":
        p.ros_version = 1
    report = describe(load_manifest(EXAMPLE if defect == "named_expected" else project))
    inspect_graph(graph, report)
    assert report["differences"]
    with pytest.raises(AdapterError):
        _match(report["endpoints"][0], peers)


@pytest.mark.parametrize("bad", ["unknown", "null", "both", "missing", "outputs", "services", "placeholder"])
def test_invalid_yaml(project, bad):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    spec = doc["io"]["inputs"]["joints"]
    if bad in ("outputs", "services"):
        bare(next(iter(doc["io"][bad].values())))
    elif bad == "both":
        spec["node"] = None
    elif bad == "missing":
        spec.pop("source")
    elif bad == "placeholder":
        spec.pop("source")
        spec["node"] = "/" + MARK
    else:
        spec["source"] = None if bad == "null" else "auto"
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError):
        load_manifest(project)


@pytest.mark.parametrize("first, second", [("q1", "pressure"), ("pressure", "q1")])
def test_shared_mapped_topic_requires_same_source(project, first, second):
    doc = yaml.safe_load((ROOT / "docs/config/sim2real-mapped.yaml").read_text())
    inputs = doc["io"]["inputs"]
    bare(inputs[first])
    path = profile_path(project)
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ManifestError, match="conflicting shared topic"):
        load_manifest(project)
    bare(inputs[second])
    path.write_text(yaml.safe_dump(doc))
    ep = next(e for e in describe(load_manifest(project))["endpoints"] if e["name"] == "/q1")
    assert set(ep["bindings"]) == {"pressure", "q1"}
    assert _match(ep, [peer(MARK, ep["type"], "RELIABLE", MARK)]) == {
        "depth": 1, "reliability": "reliable", "durability": "volatile"}


@pytest.mark.parametrize("native", [True, False])
def test_lowstate_discovery_with_and_without_ros_node(project, native):
    kind = "unitree_go/msg/LowState"
    spec = dict(topic="/lowstate", type=kind, qos=dict(reliability="reliable", durability="volatile"),
                fields=dict(items="motor_state", position="q", velocity="dq", effort="tau_est"))
    spec.update({"source": "bare_dds"} if native else {"node": "/device_manager_node"})
    profile_path(project).write_text(yaml.safe_dump({"io": {"inputs": {"feedback": spec}}}))
    report = describe(load_manifest(project))
    graph = Graph()
    graph.get_node_names_and_namespaces = lambda: [] if native else [("device_manager_node", "/")]
    peers = graph.publishers["/lowstate"] = [
        peer(MARK if native else "device_manager_node", kind, "RELIABLE", MARK if native else "/")]
    inspect_graph(graph, report)
    assert not report["differences"]
    assert _match(report["endpoints"][0], peers)["reliability"] == "reliable"
