"""Constant and unused-row writers for compact mapped commands."""

import pytest

from omo.adapter.constants import compile_constants

BINDING = dict(
    joints=["j1", "j2"],
    fields=dict(items="bus.motor", position="target.q", id="id", stamp="header.stamp"),
    selectors=[{"id": 4}, {"id": 3}],
)


def test_active_constants_and_vendor_rows_are_isolated_across_config_slots_and_packets():
    binding = dict(
        joints=[f"j{i}" for i in range(12)], unused=list(range(12, 20)),
        fields=dict(items="motor_cmd", position="q", velocity="dq", kp="kp", kd="kd", effort="tau"),
        constants={"packet": {"head": [254, 239], "level_flag": 255, "gpio": 0},
                   "joints": {"mode": 1, "aux.bytes": [100, 5]}},
    )
    stop = dict(q=2146000000., dq=16000., kp=0, kd=0, tau=0., mode=0)
    vendor = {**stop, "aux.bytes": [8, 9]}
    apply = compile_constants((binding,), unused=vendor)
    binding["unused"].clear()
    binding["constants"]["packet"]["head"][0] = binding["constants"]["joints"]["aux.bytes"][0] = 0
    vendor["q"] = vendor["aux.bytes"][0] = 0
    for _ in range(2):
        active = [dict(q=i, dq=0., kp=10., kd=1., tau=0.) for i in range(12)]
        packet = {"motor_cmd": [row.copy() for row in active]}
        apply(packet)
        rows = packet["motor_cmd"]
        expected = [dict(row, mode=1, aux={"bytes": [100, 5]}) for row in active]
        expected += [dict(stop, aux={"bytes": [8, 9]})] * 8
        assert packet == {"head": [254, 239], "level_flag": 255, "gpio": 0, "motor_cmd": expected}
        packet["head"][0] = rows[0]["aux"]["bytes"][0] = rows[12]["q"] = rows[12]["aux"]["bytes"][0] = 0
        assert rows[1]["aux"]["bytes"] == [100, 5]
        assert rows[13]["q"] == stop["q"] and rows[13]["aux"]["bytes"] == [8, 9]


def test_shared_packet_and_interior_unused_slots_preserve_routed_order():
    left = dict(joints=["j1", "j2"], unused=[0, 2, 3],
                fields=dict(items="bus.motor", velocity="target.dq", stamp="header.stamp"),
                constants={"joints": {"target.safe": True}})
    right = dict(joints=["j3"], fields=dict(items="other", effort="tau", stamp="header.stamp"),
                 constants={"joints": {"mode": "on"}})
    scalar = dict(joint="j4", fields=dict(position="arm.q"), constants={"packet": {"header.source": "test"}})
    parallel = dict(joints=["j5", "j6"], fields=dict(effort="arm.tau"), constants={"packet": {"arm.enabled": False}})
    apply = compile_constants((left, right, scalar, parallel), {"target.dq": 8., "target.safe": False})
    packet = dict(bus={"motor": [{"target": {"dq": v}} for v in (7., 2.)]},
                  other=[{"tau": 4.}], header={"stamp": 1}, arm={"q": 4., "tau": [1., 2.]})
    apply(packet)
    assert packet == dict(
        bus={"motor": [{"target": {"dq": v, "safe": v != 8.}} for v in (8., 7., 8., 8., 2.)]},
        other=[{"tau": 4., "mode": "on"}],
        header={"stamp": 1, "source": "test"}, arm={"q": 4., "tau": [1., 2.], "enabled": False},
    )


@pytest.mark.parametrize("constants", [
    {"joints": {"target.q": 1}}, {"joints": {"id": 7}}, {"joints": {"id.number": 0}},
    {"joints": {"target": 1}}, {"joints": {"mode": 1, "mode.value": 2}},
    {"packet": {"bus.motor": [1, 2]}}, {"packet": {"bus": 3}}, {"packet": {"bus.motor.q": 2}},
    {"packet": {"header.stamp": 0}}, {"packet": {"header": 0}}, {"packet": {"header.stamp.sec": 0}},
    {"packet": {"arm.tau": [0]}}, {"packet": {"arm.q": 0}}, {"packet": {"arm.mode": 1}},
])
def test_conflicts_are_rejected_at_compile_time(constants):
    with pytest.raises(ValueError, match="conflict"):
        compile_constants((dict(BINDING, constants=constants),
                           dict(joint="j4", fields=dict(position="arm.q"), constants={"packet": {"arm.mode": 1}}),
                           dict(joints=["j5"], fields=dict(effort="arm.tau"))))


@pytest.mark.parametrize("vendor", [
    None, {}, {"target.q": 1, "mode": 0}, {"id": 2, "mode": 0}, {"target.q": 1, "id": 2},
    {"target.q": [1], "id": 2, "mode": 0}, {"target.q": 0., "id": 2, "mode": float("nan")},
])
def test_vendor_row_must_cover_all_dynamic_and_constant_fields(vendor):
    with pytest.raises(ValueError):
        compile_constants((dict(BINDING, unused=[2], constants={"joints": {"mode": 1}}),), vendor)


def test_unused_rows_may_repeat_a_sentinel_but_never_an_active_identity():
    binding = dict(BINDING, unused=[2, 3])
    with pytest.raises(ValueError, match="active id"):
        compile_constants((binding,), {"target.q": 1, "id": 4})
    apply = compile_constants((binding,), {"target.q": 1, "id": 0})
    packet = {"bus": {"motor": [{"id": 4}, {"id": 3}]}}
    apply(packet)
    assert [m["id"] for m in packet["bus"]["motor"]] == [4, 3, 0, 0]

    binding = dict(fields=dict(items="rows", name="address.name", effort="tau"), joints=["j1"], unused=[1])
    vendor = {"address.name": "hip", "tau": 0}
    with pytest.raises(ValueError, match="active name"):
        compile_constants((dict(binding, selectors=[{"name": "hip"}]),), vendor)
    apply = compile_constants((binding,), vendor)
    with pytest.raises(ValueError, match="unused name"):
        apply({"rows": [{"address": {"name": "hip"}, "tau": 2}]})


@pytest.mark.parametrize("key", [
    "", "a.", ".b", "a..b", "a b", "_a", "a." * 24 + "b", 0,
    "bus.motor[0].q", "motor[*].mode", "motor[12:20]", "motor[1:2].id",
])
def test_constants_use_plain_field_paths_only(key):
    with pytest.raises(ValueError, match="invalid constant field"):
        compile_constants((dict(BINDING, constants={"packet": {key: 1}}),))


@pytest.mark.parametrize("value", [
    None, [], {}, float("inf"), [float("nan")], [["nested"]], {"bad": None}, [dict(q=1)],
])
def test_invalid_values(value):
    with pytest.raises(ValueError):
        compile_constants((dict(BINDING, constants={"joints": {"extra": value}}),))


@pytest.mark.parametrize("constants", [None, [], {"head": [1, 2]}, {"joints": 0}, {"packet": {}}])
def test_invalid_scopes(constants):
    with pytest.raises(ValueError, match="constants mapping"):
        compile_constants((dict(BINDING, constants=constants),))


@pytest.mark.parametrize("extra", [{"unused": [1]}, {"constants": {"joints": {"mode": 1}}}])
def test_row_writes_require_an_item_array(extra):
    with pytest.raises(ValueError, match="fields.items"):
        compile_constants((dict(joints=["j1"], fields={"position": "q"}, **extra),), {"q": 0})


def test_bounded_expansion():
    with pytest.raises(ValueError, match="too many"):
        compile_constants((dict(BINDING, constants={"joints": {"bytes": [1] * 32769}}),))


@pytest.mark.parametrize("indices", [[], None, 0, [0, 0], [1, 0], [-1], [True], [3], [99999999], list(range(4095))])
def test_invalid_unused_indices(indices):
    with pytest.raises(ValueError, match="unused slot indices"):
        compile_constants((dict(BINDING, unused=indices),), {"id": 0, "target.q": 0.})


@pytest.mark.parametrize("packet", [{}, {"bus": None}, {"bus": {"motor": [{}]}},
                                    {"bus": {"motor": [1, 2]}}, {"bus": {"motor": [{}, {}, {}]}},
                                    {"bus": {"motor": [{"mode": 0}, {}]}}])
def test_runtime_refuses_to_drop_or_overwrite_packet_values(packet):
    apply = compile_constants((dict(BINDING, constants={"joints": {"mode": 1}}),))
    with pytest.raises(ValueError):
        apply(packet)
