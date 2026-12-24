"""Summaries of raw ROS inputs. Never infer calibration or a verified time base."""

from __future__ import annotations

import math

from .._errors import AdapterError
from .graph import INPUTS
from .samples import _field, _quat, _timestamp, _vector


def _joint_count(message, fields):
    if "items" in fields or "joints" in message:
        rows = _field(message, fields.get("items", "joints"))
        if not isinstance(rows, list):
            raise AdapterError("invalid joint list")
        names = [_field(row, fields.get("name", "name")) for row in rows]
    else:
        names = _field(message, fields.get("name", "name"))
        if not isinstance(names, list):
            raise AdapterError("invalid joint names")
    if not names or any(not isinstance(name, str) or not name for name in names):
        raise AdapterError("missing joint names")
    if len(names) != len(set(names)):
        raise AdapterError("duplicate joint names")
    return len(names)


def _complete_imu(message, fields):
    for key in ("orientation", "angular_velocity", "linear_acceleration"):
        value = _field(message, fields.get(key, key))
        covariance = message.get(key + "_covariance")
        if covariance and covariance[0] == -1:
            return False
        if key == "orientation":
            _quat(value)
        else:
            _vector(value)
    return True


def quality(report, reception):
    """Report callback frequency for each input, and quality of captured pairs.

    Age is an apparent difference in ROS seconds. Wrappers that supply no
    clock mapping must never treat a plausible age as proof of synchronization.
    """
    pairs = report["samples"]
    summary = {"calibrated": False, "pairs": len(pairs)}
    issues = []
    for role in INPUTS:
        if role not in reception:
            continue
        count, start, end = reception[role]
        result = summary[role] = {
            "count": count, "hz": (count - 1) / (end - start) if end > start else None,
            "age_ms": None, "max_age_ms": None,
            "stamp_field": None, "invalid_stamps": 0,
        }
        if role == "joint_state":
            result["joint_count"] = None
        else:
            result["complete"] = None
        fields = next((ep["fields"] for ep in report["endpoints"] if ep["role"] == role), None)
        if role == "imu" and fields is None:
            fields = next((ep["shared_imu"]["fields"] for ep in report["endpoints"] if "shared_imu" in ep), None)
        fields = fields if isinstance(fields, dict) else {}
        if role == "joint_state" and "vendor_map" in report:
            fields = {"stamp": "stamp"}
        previous = None
        for pair in pairs:
            msg = pair[role]
            try:
                if role == "joint_state":
                    length = _joint_count(msg, fields)
                    if result["joint_count"] not in (None, length):
                        issues.append("joint_state: joint count changed")
                    result["joint_count"] = length
                elif not _complete_imu(msg, fields):
                    result["complete"] = False
                elif result["complete"] is None:
                    result["complete"] = True
            except (AdapterError, TypeError, KeyError, AttributeError, IndexError, OverflowError):
                if role == "imu":
                    result["complete"] = False
                else:
                    issues.append("joint_state: invalid or missing joint list")
            result["age_ms"] = None
            if report.get("receipt_clock"):
                # Local arrival is not a measured transport delay.
                result["clock"] = "receipt"
                if path := fields.get("publish_stamp"):
                    try:
                        marker = _timestamp(msg, {"stamp": path})
                        if marker <= 0 or (previous is not None and marker <= previous):
                            raise AdapterError("unset, repeated or out-of-order publication stamp")
                        previous = marker
                    except (AdapterError, TypeError, KeyError, AttributeError, OverflowError):
                        result["invalid_stamps"] += 1
                        issues.append(f"{role}: invalid or out-of-order publication stamp")
                continue
            try:
                stamp = fields.get("stamp") or (
                    "header.meas_stamp" if "meas_stamp" in msg.get("header", {}) else "header.stamp"
                )
                if result["stamp_field"] not in (None, stamp):
                    issues.append(f"{role}: timestamp source changed")
                result["stamp_field"] = stamp
                measured = _timestamp(msg, {"stamp": stamp})
                age = pair["received_by_role_s"][role] - measured
                if measured <= 0 or not math.isfinite(age * 1000):
                    raise AdapterError("invalid stamp")
                if previous is not None and measured <= previous:
                    issues.append(f"{role}: repeated or out-of-order timestamp")
                previous = measured
                if age < 0:
                    issues.append(f"{role}: future timestamp or clock mismatch")
                result["age_ms"] = age * 1000
                if result["max_age_ms"] is None or result["age_ms"] > result["max_age_ms"]:
                    result["max_age_ms"] = result["age_ms"]
            except (AdapterError, TypeError, KeyError, AttributeError, OverflowError):
                result["invalid_stamps"] += 1
                issues.append(f"{role}: missing or invalid timestamp")
    if "imu" in summary and summary["imu"]["complete"] is False:
        issues.append("imu: orientation, angular velocity or linear acceleration unavailable")
    summary["issues"] = list(dict.fromkeys(issues))
    return summary
