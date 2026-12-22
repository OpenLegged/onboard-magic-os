"""The observation checks made faster judge exactly as they did: every verdict, every message,
in the same order — on random states, good and broken. The reference here is the previous code,
kept verbatim.
"""

import math
import random
import struct
from collections.abc import Mapping
from dataclasses import replace
from functools import partial
from types import MappingProxyType, SimpleNamespace

import numpy as np
import pytest
from botlab.compat import zip

from omo import _prepared
from omo._errors import AdapterError
from omo.contract import ACTIVE, IDLE, SIM_DATA_SHAPES, SIMULATION_INPUTS, InputStatus, RobotState
from omo.observations import (
    _IMU,
    Observations,
    _finite_coordinates,
    _SimulationData,
    _unit_quaternion,
)
from tests.omo.conftest import arm_xml
from tests.omo.test_prepared_observations import binding

mujoco = pytest.importorskip("mujoco")

def floats(*values) -> bytes:
    return struct.pack(f"<{len(values)}f", *values)


# -- the previous code, verbatim ------------------------------------------------


def reference_matches(mapping, expected):
    if type(mapping) is not dict or type(expected) is not tuple or len(mapping) != len(expected):
        return False
    for (key, value), item in zip(mapping.items(), expected):
        if type(item) is not tuple or len(item) != 2 or item[0] is not key:
            return False
        saved = item[1]
        if saved is value:
            continue
        if type(value) is not list or type(saved) is not tuple or len(value) != len(saved):
            return False
        if any(a is not b for a, b in zip(value, saved)):
            return False
    return True


def reference_read(subscription, samples):
    if not subscription.sensors and samples is None:
        return {}
    if samples is None or samples.keys() != subscription.sensors.keys():
        raise AdapterError(f"expected sensor samples for {sorted(subscription.sensors)}")
    values = {}
    for node, spec in subscription.sensors.items():
        slots = samples[node]
        if len(slots) != len(spec["dims"]):
            raise AdapterError(f"wrong number of sensor outputs for {node}")
        outputs = []
        for index, (raw, size) in enumerate(zip(slots, spec["dims"], strict=True)):
            if not isinstance(raw, bytes) or len(raw) != size * 4:
                raise AdapterError(f"sensor {node} output {index} requires {size} floats")
            vector = np.frombuffer(raw, dtype="<f4")
            if not np.isfinite(vector).all():
                raise AdapterError(f"non-finite sensor output for {node}")
            outputs.append(vector)
        if spec["type"] == "obs-camera" and spec["data"].get("includeAgeSteps"):
            age = float(outputs[1][0])
            if not age.is_integer() or not 0 <= age <= spec["data"]["maxAgeSteps"]:
                raise AdapterError(f"invalid frame age for {node}")
        values[node] = outputs
    return values


def reference_validate(self, state, *, simulation):
    if simulation and state.measurements is not None:
        raise AdapterError("hardware measurements require a measured state")
    if not simulation and (self.web or state.sensors is not None or state.parameters is not None):
        raise AdapterError("browser observations require a simulation state")
    samples = self.subscription.read(state.sensors)
    if (not isinstance(state.target_id, str) or not state.target_id
            or any(type(n) is not int or n < 0 for n in (state.generation, state.sequence))
            or (state.session is not None and (not isinstance(state.session, str) or not state.session))):
        raise AdapterError("invalid target, generation, sequence or session")
    if not math.isfinite(state.stamp) or state.stamp < 0:
        raise AdapterError("state timestamp must be finite and non-negative")
    valid = {item.name: item.valid for item in state.inputs}
    required_input = "simulation" if self.web else "joint_state"
    if len(valid) != len(state.inputs) or not valid.get(required_input):
        raise AdapterError(f"state must include one valid {required_input} input")
    for item in state.inputs:
        if not item.valid:
            raise AdapterError(f"input {item.name!r} is not valid")
    if self.web and (state.joints or state.imu is not None):
        raise AdapterError("browser samples carry simulation buffers only")
    if simulation:
        if (state.qpos is None or state.qvel is None
                or len(state.qpos) != self.model.nq or len(state.qvel) != self.model.nv):
            raise AdapterError(
                f"simulation requires full qpos[{self.model.nq}] and qvel[{self.model.nv}]"
                " including floating base and passive joints"
            )
        if not _finite_coordinates(state.qpos) or not _finite_coordinates(state.qvel):
            raise AdapterError("non-finite simulation coordinates")
        fields = {} if state.sim_data is None else state.sim_data
        if not isinstance(fields, Mapping):
            raise AdapterError("sim_data must be a mapping")
        if missing := self.sim_fields.difference(fields):
            raise AdapterError("missing simulation fields: " + ", ".join(f"sim_data.{k}" for k in sorted(missing)))
        for name, values in fields.items():
            if name not in SIM_DATA_SHAPES:
                raise AdapterError(f"unknown simulation field sim_data.{name}")
            dimension, width = SIM_DATA_SHAPES[name]
            size = getattr(self.model, dimension) * width
            if (not isinstance(values, tuple) or len(values) != size
                    or not all(map(math.isfinite, values))):
                raise AdapterError(f"simulation requires finite sim_data.{name}[{size}]")
        if any(not _unit_quaternion(state.qpos[i:i + 4]) for i in self._quaternions):
            raise AdapterError("invalid floating base or ball-joint quaternion")
    if not self.web:
        self._validate_joint_sample(state, valid, simulation)
    return samples


def reference_fill(self, state, last_action, parameters, *, simulation):
    import numpy as np
    from botlab.observations import (
        fill_observation,
        projected_gravity_from_quaternion,
        transform_vector,
    )

    samples = reference_validate(self, state, simulation=simulation)
    if state.status not in (IDLE, ACTIVE):
        raise AdapterError(f"cannot compute from a {state.status} state")
    model = self.model
    if simulation:
        qpos = np.array(state.qpos, dtype=np.float64)
        qvel = np.array(state.qvel, dtype=np.float64)
        qpos.flags.writeable = qvel.flags.writeable = False
        data = _SimulationData(qpos, qvel, state.stamp, MappingProxyType(state.sim_data or {}))
    else:
        data = SimpleNamespace(qpos=np.full(model.nq, np.nan), qvel=np.full(model.nv, np.nan))
        for joint, entry in zip(state.joints, self._joint_entries, strict=True):
            data.qpos[entry.qpos], data.qvel[entry.dof] = joint.position, joint.velocity
    context = {"model": model, "data": data, "last_action": last_action, "parameters": parameters,
               "now_seconds": state.stamp}
    if samples:
        context["samples"] = samples
    samples = context.get("samples", {})
    for index, binding_ in enumerate(self.bindings):
        source = self.subscription.sources.get(binding_["nodeId"])
        if source in samples:
            binding_["processor"].set_data_all(samples[source])
            continue
        reader = self._readers[index] if self.web and index < len(self._readers) else None
        if reader is not None and reader(binding_, context["data"], context["last_action"]):
            continue
        kind = binding_["type"]
        if not simulation and kind == "obs-mujoco-query":
            config = binding_["data"]
            name = config["target"]
            with np.errstate(over="ignore", invalid="ignore"):
                vector = transform_vector(state.measurements[name], config)
            if not np.isfinite(vector).all():
                raise AdapterError(f"non-finite measured sensor.data input for {name!r}")
            binding_["processor"].set_data(vector)
        elif (state.imu is not None and kind in _IMU and binding_["data"].get("targetKind") != "body"
                and binding_["data"].get("gravityTargetKind") != "body"):
            imu = state.imu
            if kind == "obs-imu":
                vector = (*imu.orientation, *imu.angular_velocity)
            elif kind == "obs-base-ang-vel":
                vector = imu.angular_velocity
            else:
                quat = imu.orientation if simulation else np.asarray(imu.orientation, dtype=np.float32)
                vector = projected_gravity_from_quaternion(quat)
            binding_["processor"].set_data(transform_vector(np.asarray(vector, dtype=np.float32), binding_["data"]))
        else:
            fill_observation(binding_, context)
    return data


def run(reads, fill):
    """Fill ``reads`` and hand over every node's output as the SDK wrote it."""
    fill()
    return [binding_["processor"].output_buffers[0].tolist() for binding_ in reads.bindings]


# -- what a state can be ----------------------------------------------------------


def scene():
    xml = arm_xml(floating=True).replace("<worldbody>", '<worldbody><body><freejoint/><geom size=".1"/></body>')
    return mujoco.MjModel.from_xml_string(xml)


def nodes():
    return [
        binding("obs-base-height", 1), binding("obs-base-ang-vel", 3, rootAngularVelocityFrame="body"),
        binding("obs-base-ang-vel", 3, imuSensors=True), binding("obs-projected-gravity", 3),
        binding("obs-actions", 2),
        binding("obs-dof-pos", 2, indices=[1, 0, 1], scale=[2.1, -3.1], defaultAngles=[1.0, 0.2]),
        binding("obs-dof-vel", 2, indices=[0, 1], scale=0.05), binding("obs-height-scan", 5),
    ]


def good_state(model):
    qpos = (*map(float, model.qpos0[:10]), 0.5, -0.5, 0.5, 0.5, 1.0, -0.125)
    state = RobotState("sim", 1, 0, 0.0, IDLE, (), SIMULATION_INPUTS, qpos=qpos, qvel=tuple(map(float, range(model.nv))),
                       sim_data={name: tuple(0.5 for _ in range(getattr(model, dimension) * width))
                                 for name, (dimension, width) in SIM_DATA_SHAPES.items()},
                       sensors={"obs-base-ang-vel": (floats(4, 5, 6),), "obs-height-scan": (floats(-1, -0.5, 0, 0.5, 1),)})
    return state


def column(rng, size, bad):
    values = [rng.choice([0.0, -0.0, 1.5, -7.25, 1e-40, 3.4e38, 12345.678]) for _ in range(size)]
    if size and bad == "nan":
        values[rng.randrange(size)] = float("nan")
    elif size and bad == "inf":
        values[rng.randrange(size)] = rng.choice([float("inf"), float("-inf")])
    elif bad == "short":
        values = values[:-1]
    elif bad == "long":
        values.append(0.0)
    return values


def random_state(rng, model, base):
    choice = rng.random()
    state = base
    if choice < 0.1:
        state = replace(state, qpos=state.qpos[:-1] + (float("nan"),))
    elif choice < 0.15:
        state = replace(state, qvel=state.qvel[:-1] + (float("inf"),))
    elif choice < 0.18:
        state = replace(state, qpos=state.qpos[:-1])
    elif choice < 0.21:
        state = replace(state, qpos=(*state.qpos[:7], 2.0, *state.qpos[8:]))
    elif choice < 0.24:
        state = replace(state, qvel=list(state.qvel))
    fields = dict(base.sim_data)
    for name in list(fields) + ["unknown"]:
        roll = rng.random()
        if name in fields and roll < 0.08:
            del fields[name]
        elif roll < 0.16:
            fields[name] = column(rng, len(fields[name]) if name in fields else 3, rng.choice(["nan", "inf", "short", "long"]))
        elif roll < 0.19:
            fields[name] = list(fields[name]) if name in fields else []
    state = replace(state, sim_data=fields if rng.random() > 0.03 else None)
    roll = rng.random()
    if roll < 0.08:
        state = replace(state, sensors=None)
    elif roll < 0.5:
        sensors = dict(base.sensors)
        for name in list(sensors) + ["extra"]:
            kind = rng.random()
            if kind < 0.12:
                sensors.pop(name, None)
            elif kind < 0.5:
                size = rng.choice([1, 3, 5, 7, 40, 200])
                bad = rng.random()
                raw = (floats(*[rng.choice([0.0, -0.0, 1.0, 1e-45]) for _ in range(size)]) if bad > 0.5
                       else floats(*[float("nan") if rng.random() < 0.3 else rng.choice([0.0, -0.0, 1.0])
                                     for _ in range(size)]))
                if bad < 0.12:
                    raw = raw[:-1]
                elif bad < 0.2:
                    raw = rng.choice([bytearray(raw), memoryview(raw), "text", None, raw + b"\0"])
                sensors[name] = (raw,)
            elif kind < 0.6:
                sensors[name] = ()
        state = replace(state, sensors=sensors)
    if rng.random() < 0.05:
        state = replace(state, inputs=(InputStatus("simulation", False),))
    elif rng.random() < 0.05:
        state = replace(state, stamp=rng.choice([float("nan"), -1.0]))
    elif rng.random() < 0.05:
        state = replace(state, generation=rng.choice([-1, True, 1.0]))
    return state


def outcome(function):
    """What a check came to: the samples it passed (by their bytes), or the error, by type and
    message. Whichever error either version raises, it must be the same one."""
    try:
        value = function()
    except AdapterError as error:
        return ("refused", str(error))
    except Exception as error:  # noqa: BLE001 — whichever error, it must be the same one
        return ("raised", type(error).__name__, str(error))
    if isinstance(value, dict):
        return ("samples", {name: [array.tobytes() for array in arrays] for name, arrays in value.items()})
    return ("filled", value)


# -- the comparisons ---------------------------------------------------------------


@pytest.mark.parametrize("seed", range(4))
def test_validate_and_read_judge_as_they_did(seed):
    rng, model = random.Random(seed), scene()
    reads = Observations(model, None, nodes(), web=True)
    base = good_state(model)
    seen = set()
    for _ in range(1500):
        state = random_state(rng, model, base)
        old = outcome(partial(reference_validate, reads, state, simulation=True))
        new = outcome(partial(reads.validate, state, simulation=True))
        assert new == old, (state, new, old)
        old = outcome(partial(reference_read, reads.subscription, state.sensors))
        assert outcome(partial(reads.subscription.read, state.sensors)) == old
        old = outcome(partial(run, reads, partial(reference_fill, reads, state, None, None, simulation=True)))
        after = outcome(partial(run, reads, partial(reads.fill, state, None, None, simulation=True)))
        assert after == old, (state, after, old)
        seen.add(new[0])
    assert seen == {"samples", "refused"}


def test_every_refusal_is_still_named_the_same():
    model = scene()
    reads = Observations(model, None, nodes(), web=True)
    base = good_state(model)
    refused = []
    for state in (replace(base, qpos=base.qpos[:-1] + (float("nan"),)), replace(base, qvel=base.qvel[:-1] + (float("inf"),)),
                  replace(base, qpos=base.qpos[:-1]), replace(base, qpos=(*base.qpos[:7], 2.0, *base.qpos[8:])),
                  replace(base, qvel=list(base.qvel)), replace(base, sim_data=None),
                  replace(base, sim_data={"ctrl": (1.0, float("inf"))}), replace(base, sim_data={"unknown": ()}),
                  replace(base, sim_data={"ctrl": (float("nan"), 0.0)}), replace(base, sim_data={"cvel": (0.0,)}),
                  replace(base, sim_data={"xpos": [0.0] * 12}), replace(base, sim_data={}),
                  replace(base, sensors=None), replace(base, sensors={}),
                  replace(base, sensors={**base.sensors, "obs-height-scan": (floats(-1, -0.5, 0),)}),
                  replace(base, sensors={**base.sensors, "obs-height-scan": (floats(0, float("inf"), 0, 0, 1),)}),
                  replace(base, sensors={**base.sensors, "obs-height-scan": (floats(0, 0, 0, 0, 1) + b"\0",)}),
                  replace(base, sensors={**base.sensors, "obs-base-ang-vel": (b"",)}),
                  replace(base, sensors={**base.sensors, "obs-height-scan": (memoryview(floats(0, 0, 0, 0, 1)),)}),
                  replace(base, sensors={**base.sensors, "obs-height-scan": ("0 0 0 0 1",)}),
                  replace(base, sensors={**base.sensors, "obs-base-ang-vel": ()}),
                  replace(base, sensors={**base.sensors, "extra": (floats(0),)}),
                  replace(base, inputs=(InputStatus("simulation", False),)),
                  replace(base, stamp=-1.0), replace(base, generation=True),
                  replace(base, status="fault")):
        old = outcome(partial(run, reads, partial(reference_fill, reads, state, None, None, simulation=True)))
        new = outcome(partial(run, reads, partial(reads.fill, state, None, None, simulation=True)))
        assert new == old, new
        if new[0] == "refused":
            refused.append(new[1])
    assert len(set(refused)) >= 15  # each refusal of the gate, by its own message


@pytest.mark.parametrize("seed", range(3))
def test_a_binding_is_still_read_as_unchanged_only_when_it_is(seed):
    rng = random.Random(seed)
    pool = [0.0, -0.0, 1, 1.0, True, "a", None, [1, 2], [0.0, -0.0], (1, 2)]
    for _ in range(4000):
        original = {}
        for key in ("nodeId", "type", "data", "processor", "scale", "defaultAngles", "indices", "flag", "extra"):
            if rng.random() < 0.75:
                original[key] = rng.choice(pool)
        if "defaultAngles" in original:
            original["defaultAngles"] = [rng.choice([0.0, -0.0, 1.0, 2.0]) for _ in range(rng.randint(0, 6))]
        live = dict(original)
        for _ in range(rng.randint(0, 3)):
            key = rng.choice(list(original) + ["new"])
            roll = rng.random()
            if roll < 0.25:
                live.pop(key, None)
            elif roll < 0.5:
                live[key] = rng.choice(pool)
            elif roll < 0.7 and type(live.get(key)) is list and live[key]:
                live[key][rng.randrange(len(live[key]))] = rng.choice([0.0, -0.0, 1.0, 99])
            elif roll < 0.85 and type(live.get(key)) is list:
                live[key] = list(live[key])
            elif len(live) > 1:
                first = next(iter(live))
                live[key] = live.pop(first)
        for as_config in (False, True):
            saved = _prepared._saved(original, lists_as_tuples=as_config)
            old = reference_matches(live, saved[0])
            new = _prepared._same(live, saved)
            assert new == old, (original, live, as_config, new, old)


def test_prepared_readers_still_step_aside_for_a_changed_binding():
    model = scene()
    node = binding("obs-dof-pos", 2, indices=[0, 1], scale=[0.0, 1.0])
    reads = Observations(model, None, [node], web=True)
    assert not reads.subscription.sensors
    state = replace(good_state(model), sensors=None)
    with np.errstate(all="ignore"):
        reads.fill(state, None, None, simulation=True)
        node["data"]["scale"][0] = -0.0
        reads.fill(state, None, None, simulation=True)
        assert np.signbit(reads.values()["obs-dof-pos"][0])
        node["data"]["indices"][1] = 9
        with pytest.raises(ValueError, match="source index 9"):
            reads.fill(state, None, None, simulation=True)
        node["data"]["indices"] = [0, 1]
        reads.fill(state, None, {}, simulation=True)
        node["nodeId"] = "renamed"
        reads.fill(state, None, {}, simulation=True)
        assert list(reads.values()) == ["renamed"]


def test_binding_plan_is_rebuilt_when_the_bindings_change():
    model = scene()
    first = binding("obs-dof-pos", 2, indices=[1, 0])
    second = binding("obs-dof-vel", 2, indices=[0, 1])
    reads = Observations(model, None, [first], web=True)
    state = replace(good_state(model), sensors=None)
    reads.fill(state, None, None, simulation=True)
    assert list(reads.values()) == ["obs-dof-pos"]
    expected = Observations(model, None, [second], web=True)
    expected.fill(state, None, None, simulation=True)
    reads.bindings = [second]
    reads.fill(state, None, None, simulation=True)
    assert reads.values() == expected.values()
    reads.bindings[:] = [first]
    reads.fill(state, None, None, simulation=True)
    assert list(reads.values()) == ["obs-dof-pos"]
