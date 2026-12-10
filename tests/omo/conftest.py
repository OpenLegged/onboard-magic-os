"""A complete manifest for a fictional robot — no field pending, no vendor
knowledge — plus the paths of the committed adapter packages and small helpers
to edit a manifest by dotted path."""
from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = ROOT / "adapters" / "_template"
Q1 = ROOT / "adapters" / "q1"

BEHAVIORS = ("standby", "stop", "hold", "stand")
IO = ("joint_state", "imu", "joint_command", "rates", "qos", "clocks", "freshness")
LIMITS = ("position", "velocity", "effort", "gains", "slew")
PROTECTION = ("sender_watchdog", "hal_or_hardware_watchdog", "stop_receipt")


def writer(writer_id: str) -> dict:
    return {
        "id": writer_id,
        "active_if": ["running", writer_id],
        "stop": ["stop", writer_id],
        "start": ["start", writer_id],
    }


def complete_document() -> dict:
    return {
        "adapter": {"id": "example", "version": "1.0.0", "interface_version": 1},
        "robot": {
            "model": "Example X",
            "hardware_revision": "rev A",
            "model_asset": {"path": "assets/robot.xml", "sha256": "0" * 64},
        },
        "capabilities": {"command_modes": ["position_pd"], "sensors": ["joint_state", "imu"]},
        "joints": {
            "canonical_order": ["hip", "knee"],
            "vendor_map": {"hip": "Hip", "knee": "Knee"},
            "groups": {"legs": ["hip", "knee"]},
            "state_space": "joint",
            "command_space": "joint",
            "transmission_plugin": "identity",
        },
        "limits": {name: {"hip": [-1.0, 1.0]} for name in LIMITS},
        "behaviors": {name: {"mode": "position_pd"} for name in BEHAVIORS},
        "io": {name: {"topic": f"/example/{name}"} for name in IO},
        "ownership": {
            "command_timeout_s": 10.0,
            "poll_interval_s": 0.2,
            "acquire": {"probe": ["count"], "settle_timeout_s": 5.0},
            "release": {"timeout_s": 10.0},
            "vendor_writers": [writer("vendor_controller"), writer("policy_runtime")],
            "resources": [],
        },
        "protection": {name: {"verified": True} for name in PROTECTION},
        "selfcheck": [{"check": "versions"}],
        "calibration_schema": "calibration.schema.json",
    }


def locate(document, path: str):
    """The container holding the last segment of a path such as ``a.b[0].c``."""
    *parents, key = re.findall(r"[^.\[\]]+|\[\d+\]", path)
    for part in parents:
        document = document[int(part[1:-1])] if part.startswith("[") else document[part]
    return document, int(key[1:-1]) if key.startswith("[") else key


def set_field(document, path: str, value) -> None:
    parent, key = locate(document, path)
    parent[key] = value


def remove_field(document, path: str) -> None:
    parent, key = locate(document, path)
    del parent[key]
