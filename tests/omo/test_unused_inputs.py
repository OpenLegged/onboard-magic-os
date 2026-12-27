"""Physical input holes must never participate in joint identity lookup."""
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError
from omo.adapter import validate_manifest
from omo.real import describe
from omo.real.mapped_inputs import InputMap
from omo.real.stream import _feedback_config
from tests.omo.test_ros1_wire import _frame, _shared
from tests.omo.test_ros1_wire import probe as probe
from tests.omo.test_vendor_routes import ARM, HIP, KNEE
from tests.omo.test_vendor_routes import arm as arm


def _mapping(arm):
    report = describe(validate_manifest(arm, path=ARM))
    return InputMap(report["endpoints"], report["vendor_map"])


def _positions(mapping, packet):
    role, = mapping.sources
    joint, _, _ = mapping.assemble({role: packet}, {role: 1.}, receipt=True)
    return joint["position"]


@pytest.mark.parametrize("items", [True, False])
@pytest.mark.parametrize(("kind", "value"), [("id", 0), ("name", "hip")])
def test_skip_before_identity_lookup_without_renumbering(arm, items, kind, value):
    io = arm["io"]
    routes = io["vendor_map"]
    routes["joint0"]["input"] = f"lowstate.joints[{kind}={value}]"
    routes["joint1"]["input"] = "lowstate.joints[3]"
    routes["$unused"] = {"input": "lowstate.joints[0:2]"}
    if not items:
        del io["inputs"]["lowstate"]["fields"]["joints"]["items"]
    mapping = _mapping(arm)

    def positions(rows):
        packet = {"motors": rows} if items else {
            key: [row.get(key) for row in rows] for key in (kind, "q", "dq", "tau")
        }
        return _positions(mapping, packet)

    hip = {**HIP, kind: value}
    knee = {**KNEE, kind: 1 if kind == "id" else "knee"}
    assert positions([hip, {}, hip, knee]) == [HIP["q"], KNEE["q"]]
    with pytest.raises(AdapterError, match="duplicate joint"):
        positions([{}, {}, hip, knee, hip])
    with pytest.raises(AdapterError, match="missing joint"):
        positions([hip, {}, knee, knee])


def test_implicit_indices_and_trailing_hole_bounds(arm):
    arm["io"]["vendor_map"] = {"$unused": {"input": ["lowstate.joints[1]", "lowstate.joints[3]"]}}
    mapping = _mapping(arm)
    assert _positions(mapping, {"motors": [HIP, {}, KNEE, {}]}) == [HIP["q"], KNEE["q"]]
    with pytest.raises(AdapterError, match="unused input slot out of range"):
        _positions(mapping, {"motors": [HIP, {}, KNEE]})


def test_grouped_name_shorthand_still_looks_up_names_with_unused_rows(arm):
    arm["io"]["vendor_map"] = {"joint0": "hip", "$unused": {"input": "lowstate.joints[1]"}}
    mapping = _mapping(arm)
    rows = [dict(KNEE, name="joint1"), {"name": "hip"}, dict(HIP, name="hip")]
    assert _positions(mapping, {"motors": rows}) == [HIP["q"], KNEE["q"]]


def test_older_native_module_only_needs_upgrade_for_input_holes(arm):
    api = SimpleNamespace(VENDOR_ROUTES=1)
    port = SimpleNamespace(_node=SimpleNamespace(api=api), _subscriptions={"joint_state": 0}, _mapped=None)
    for unused in (False, True):
        if unused:
            arm["io"]["vendor_map"]["$unused"] = {"input": "lowstate.joints[0]"}
        port.manifest = validate_manifest(arm, path=ARM)
        port.io = port.manifest.document["io"]
        if unused:
            with pytest.raises(AdapterError, match="rebuild.*unused input"):
                _feedback_config(port)
            api.UNUSED_INPUTS = 1
        _feedback_config(port)


@pytest.mark.parametrize("items", [True, False])
def test_native_skips_invalid_and_duplicate_identities_before_matching(probe, items):
    schema, config = _shared(items)
    binding = config["sources"][0][1]["bindings"]["low"]
    binding["unused"] = [0, 4]
    frame = _frame()
    frame["axes"][0].update(id=-1, label="A")
    frame["axes"].append(frame["axes"][1])
    if not items:
        rows = frame.pop("axes")
        for key in ("label", "id", "q", "v", "tau"):
            frame[key] = [row.get(key, 0.) for row in rows]
    (joint, _), = probe.feedback(schema, config, [frame])
    assert joint[2]["position"] == [1., 2., 3.]
    binding["unused"].append(5)
    with pytest.raises(ValueError, match="unused input slot out of range"):
        probe.feedback(schema, config, [frame])
