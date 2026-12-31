"""Explicit physical startup choices, never inferred from simulation defaults."""
from __future__ import annotations

from ..adapter.manifest import ManifestError


def choices(document):
    if "real_motion" not in document:
        return None
    spec = document["real_motion"]
    if (not isinstance(spec, dict) or set(spec) - {"default", "options", "transition"}
            or type(spec.get("default")) is not int or not isinstance(spec.get("options"), list)):
        raise ManifestError("real_motion requires an integer default and discrete options")
    seen = set()
    for item in spec["options"]:
        if (not isinstance(item, dict) or set(item) != {"label", "value"}
                or not isinstance(item["label"], str) or not item["label"].strip()
                or type(item["value"]) is not int or abs(item["value"]) > 2**53 - 1
                or item["value"] in seen):
            raise ManifestError("real_motion options require labels and unique safe integer values")
        seen.add(item["value"])
    if spec["default"] not in seen:
        raise ManifestError("real_motion must allow the project default")
    from .transition import validate
    validate(spec)
    return spec


def select(document, request):
    spec = choices(document)
    if spec is None or "calibration" in request:
        if "motion_id" in request:
            raise ManifestError("This device does not support real motion selection for this start")
        return None
    value = request.get("motion_id", spec["default"])
    if type(value) is int:
        for item in spec["options"]:
            if item["value"] == value:
                return item
    raise ManifestError("Invalid real motion selection for this build")


def apply(project, document, selected):
    spec = choices(document)
    if spec is None and selected is None:
        return
    if not isinstance(selected, dict) or select(document, {"motion_id": selected.get("value")}) != selected:
        raise ManifestError("Physical motion selection changed before policy startup")
    project.set_start_motion(spec, selected["value"])
