"""Derive a web HIL subscription from BotLab's live observation bindings.

The page resolves scene objects and emits the same values as its observation
nodes. The controller consumes those slots without a second scene model.
"""
from __future__ import annotations

import json
import sys

import numpy as np

from ._errors import AdapterError
from .contract import SIM_DATA_SHAPES

_STREAMS = ("obs-camera", "obs-height-scan", "obs-ray-scan", "obs-sensor-samples")
SCENE_NODES = (
    *_STREAMS, "obs-mujoco-query", "obs-projected-gravity", "obs-user-input",
    "obs-base-height", "obs-base-lin-vel", "obs-base-ang-vel", "obs-imu",
)


def _query_fields(query):
    from botlab import observations

    if query in observations.ROW_QUERIES:
        field = observations.ROW_QUERIES[query][1]
        if field in observations.SNAPSHOT_FIELDS:
            raise AdapterError(f"{query} requires unavailable contact snapshot {field}")
    elif query in observations.SENSOR_QUERIES:
        field = "sensordata"
    else:
        field = (observations.RAW_QUERIES.get(query) or observations.JOINT_QUERIES.get(query)
                 or observations.SCALAR_ENTITY_QUERIES.get(query))
    if field in ("qpos", "qvel"):
        return set()
    if field not in SIM_DATA_SHAPES:
        raise AdapterError(f"unsupported simulation query {query!r}")
    return {field}


def simulation_fields(bindings):
    fields = set()
    for binding in bindings:
        if binding["type"] == "obs-mujoco-query":
            fields.update(_query_fields(binding["data"].get("query")))
    return fields


def _sensor(binding):
    data = dict(binding["data"])
    if binding.get("namePrefix"):
        data["namePrefix"] = binding["namePrefix"]
    if binding["type"] == "obs-camera":
        from botlab.observations import camera_frame_size, camera_output_mode

        width, height = camera_frame_size(data)
        data.update(width=width, height=height, outputMode=camera_output_mode(data))
    return {"type": binding["type"], "id": binding["nodeId"], "data": data,
            "dims": [len(slot) for slot in binding["processor"].output_buffers]}


class HilSubscription:
    def __init__(self, model, bindings, *, web, free_roots):
        self.robot = {"nq": model.nq, "nv": model.nv} if web else None
        self.fields = set() if web else simulation_fields(bindings)
        self.sensors = {}
        self.sources = {}
        #: The fixed buffer the samples are copied into, its check and the places of the slots.
        self._buffer, self._check, self._places = None, None, None
        slots = {}
        for binding in bindings:
            kind, data = binding["type"], binding["data"]
            if kind not in SCENE_NODES:
                continue
            if not web:
                if kind in _STREAMS:
                    raise AdapterError(f"{kind} needs an external sensor stream not supplied by this backend")
                continue
            # Free-base readers already have the robot coordinates. Resolve
            # named entities, contact data and sensor channels in the scene.
            is_free = binding.get("qposOffset", 0) in free_roots
            if is_free and kind not in _STREAMS and kind not in ("obs-mujoco-query", "obs-user-input"):
                if (data.get("targetKind") != "body" and data.get("gravityTargetKind") != "body"
                        and not data.get("imuSensors")):
                    continue
            node = _sensor(binding)
            if kind == "obs-user-input":
                node["data"] = {"keys": data["keys"], "dim": data["dim"]}
            # Fan one scene sample out to every branch reading the same
            # scoped signal. Cameras may carry per-node noise and age.
            key = json.dumps([kind, node["data"], node["dims"]], sort_keys=True)
            source = node["id"] if kind == "obs-camera" else slots.setdefault(key, node["id"])
            self.sources[node["id"]] = source
            self.sensors.setdefault(source, node)

    def describe(self, plans, parameters):
        project = {"plans": plans, "fields": sorted(self.fields)}
        if self.robot:
            project["robot"] = self.robot
        if self.sensors:
            project["sensors"] = list(self.sensors.values())
        if parameters:
            project["parameters"] = sorted(parameters)
        return project

    def _settle(self):
        """Where every slot's bytes go, its view, and which floats belong to which node: once."""
        if sys.byteorder != "little":  # the bytes are copied in as they are
            raise AdapterError("sensor samples are little-endian float32; this host is not")
        from botlab._runtime._checks import nonfinite

        buffer = np.zeros(sum(sum(spec["dims"]) for spec in self.sensors.values()), np.float32)
        floats = memoryview(buffer)  # float for float: where a frame's age is read
        bytes_ = floats.cast("B")
        nodes, values, ranges, ages, start = [], {}, [], [], 0
        for node, spec in self.sensors.items():
            slots, views = [], []
            for index, size in enumerate(spec["dims"]):
                views.append(buffer[start:start + size])
                slots.append((index, 4 * size, bytes_[4 * start:4 * (start + size)]))
                start += size
            nodes.append((node, tuple(slots)))
            values[node] = views
            ranges.append((node, start))
            if spec["type"] == "obs-camera" and spec["data"].get("includeAgeSteps"):
                # A depth frame's age follows the image, before any gimbal angles.
                first = start - sum(spec["dims"]) + spec["dims"][0]  # the slot after the image
                ages.append((node, floats[first:first + 1], spec["data"]["maxAgeSteps"]))
        self._buffer, self._check, self._values = buffer, nonfinite(), values
        self._nodes, self._ranges, self._ages = tuple(nodes), tuple(ranges), tuple(ages)
        self._places = True

    def read(self, samples):
        """Check the entire sensor snapshot before passing any slot to the SDK.

        Once the places of the slots are settled, a step does no more than this: the snapshot's
        names against the expected ones (a missing or an extra sample fails), each slot's type
        and length, one copy of its bytes into the fixed float32 buffer whose views are the
        SDK's inputs, and one compiled call over the whole buffer (a NaN anywhere fails, naming
        the node). The same views are handed back for as long as the layout holds."""
        if not self.sensors and samples is None:
            return {}
        if samples is None or samples.keys() != self.sensors.keys():
            raise AdapterError(f"expected sensor samples for {sorted(self.sensors)}")
        if self._places is None:
            self._settle()
        for node, slots in self._nodes:
            outputs = samples[node]
            if len(outputs) != len(slots):
                raise AdapterError(f"wrong number of sensor outputs for {node}")
            for index, extent, place in slots:
                raw = outputs[index]
                if not isinstance(raw, bytes) or len(raw) != extent:
                    raise AdapterError(f"sensor {node} output {index} requires {extent // 4} floats")
                place[:] = raw
        bad = self._check(self._buffer)
        if bad >= 0:
            for node, end in self._ranges:
                if bad < end:
                    raise AdapterError(f"non-finite sensor output for {node} at index {bad}")
        for node, age, limit in self._ages:
            age = age[0]  # a Python float out of the frame, no NumPy object made
            if not age.is_integer() or not 0 <= age <= limit:
                raise AdapterError(f"invalid frame age for {node}")
        return self._values
