"""Derive a web HIL subscription from BotLab's live observation bindings.

The page resolves scene objects and emits the same values as its observation
nodes. The controller consumes those slots without a second scene model.
"""
from __future__ import annotations

import json
import math
import struct

from botlab.compat import zip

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


#: Up to this many values, a sensor slot is read for finiteness element by element in Python;
#: from more on, by numpy at once. Measured on an i7-13790F (Python 3.10, numpy 2.2): 16 values
#: take 0.35 us in Python against 0.95 through numpy, 64 take 0.8 either way.
_SHORT = 32
_numpy = None  # numpy, once a sample is read: importing this module stays light


def _arrays():
    global _numpy
    if _numpy is None:
        import numpy
        _numpy = numpy
    return _numpy


class HilSubscription:
    def __init__(self, model, bindings, *, web, free_roots):
        self.robot = {"nq": model.nq, "nv": model.nv} if web else None
        self.fields = set() if web else simulation_fields(bindings)
        self.sensors = {}
        self.sources = {}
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

    def read(self, samples):
        """Check the entire sensor snapshot before passing any slot to the SDK."""
        if not self.sensors and samples is None:
            return {}
        np = _arrays()

        if samples is None or samples.keys() != self.sensors.keys():
            raise AdapterError(f"expected sensor samples for {sorted(self.sensors)}")
        values = {}
        for node, spec in self.sensors.items():
            slots = samples[node]
            dims = spec["dims"]
            if len(slots) != len(dims):
                raise AdapterError(f"wrong number of sensor outputs for {node}")
            outputs = []
            for index, (raw, size) in enumerate(zip(slots, dims, strict=True)):
                if not isinstance(raw, bytes) or len(raw) != size * 4:
                    raise AdapterError(f"sensor {node} output {index} requires {size} floats")
                vector = np.frombuffer(raw, dtype="<f4")
                if size > _SHORT:
                    finite = np.isfinite(vector).all()
                else:
                    finite = all(map(math.isfinite, struct.unpack(f"<{size}f", raw)))
                if not finite:
                    raise AdapterError(f"non-finite sensor output for {node}")
                outputs.append(vector)
            if spec["type"] == "obs-camera" and spec["data"].get("includeAgeSteps"):
                # A depth frame's age follows the image, before any gimbal angles.
                age = float(outputs[1][0])
                if not age.is_integer() or not 0 <= age <= spec["data"]["maxAgeSteps"]:
                    raise AdapterError(f"invalid frame age for {node}")
            values[node] = outputs
        return values
