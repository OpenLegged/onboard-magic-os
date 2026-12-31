import pytest

from omo.real.warmup_graph import deterministic


@pytest.mark.parametrize("op,domain,allowed", [
    ("Relu", "", True), ("MatMul", "", True), ("RandomNormal", "", False),
    ("RandomUniformLike", "", False), ("Dropout", "", False), ("Loop", "", False),
    ("If", "", False), ("Multinomial", "", False), ("Relu", "private", False),
])
def test_only_known_deterministic_operations(op, domain, allowed):
    from onnx import helper

    graph = helper.make_graph([helper.make_node(op, ["x"], ["y"], domain=domain)], "policy", [], [])
    model = helper.make_model(graph).SerializeToString()
    assert deterministic(model) is allowed


def test_unknown_sources_cannot_be_warmed(monkeypatch):
    from omo.manage import _host_environment

    for raw in (None, b"", b"\x3a\x7f", "model.onnx"):
        assert not deterministic(raw)
    monkeypatch.setenv("OMO_POLICY_WARMUP", "1")
    assert _host_environment()["OMO_POLICY_WARMUP"] == "1"
