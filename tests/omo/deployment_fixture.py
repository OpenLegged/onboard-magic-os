"""Serialize the normalized two-joint bench fixture as a deployed BotLab project."""
import json
import os
from pathlib import Path

import botlab
import yaml

import omo
from omo.adapter import load_manifest
from tests.omo.conftest import EXAMPLE, complete_document, direct_document


def controller_pythonpath():
    # A controller changes directory, so relative PYTHONPATH entries no longer work.
    return os.pathsep.join(str(Path(pkg.__file__).resolve().parents[1]) for pkg in (omo, botlab))


def ownership_document():
    doc = direct_document()
    doc["lifecycle"] = complete_document()["lifecycle"]
    return doc


def sim2real_document(profile):
    """Only the public configuration belongs in config/sim2real.yaml."""
    source = profile["io"]

    def topic(role):
        if role == "joint_command" and "outputs" in source:
            spec = dict(source["outputs"]["motors"])
            selected = spec.pop("joints")
            assert selected == profile["joints"]["canonical_order"]
        else:
            spec = dict(source[role])
        if role == "joint_state":
            spec["fields"] = {k: v for k, v in spec["fields"].items() if k != "stopped"}
        qos = source["qos"].get(role)
        if qos is not None:
            spec["qos"] = qos
        return spec

    inputs = {"joints": topic("joint_state")}
    if source.get("imu"):
        inputs["imu"] = topic("imu")
    io = {
        "inputs": inputs,
        "outputs": {"motors": topic("joint_command")},
        "command_hz": source["rates"]["command_hz"],
        "vendor_map": profile["joints"]["vendor_map"],
    }
    services = {key: value for key, value in source.get("services", {}).items() if key != "stop"}
    if services:
        io["services"] = services
    if source.get("clocks"):
        io["clocks"] = {"joints" if key == "joint_state" else key: value
                        for key, value in source["clocks"].items()}

    doc = {"io": io, "lifecycle": profile["lifecycle"]}
    if "real_motion" in profile:
        doc["real_motion"] = profile["real_motion"]
    if "inference" in profile:
        doc["inference"] = profile["inference"]
    calibration = profile.get("calibration")
    if calibration:
        doc["calibration"] = {key: calibration[key] for key in ("device_id", "joints", "imu", "sine_max_velocity")
                              if calibration.get(key) is not None}
    watchdog = profile.get("protection", {}).get("sender_watchdog") or {}
    timers = {key: watchdog[key] for key in ("ttl_s", "health_s", "target_timeout_s") if key in watchdog}
    if timers:
        doc["sender_watchdog"] = timers
    return doc


def deployment_files(doc, files=()):
    """HIL settings stand alone. Real I/O also needs robot metadata and its resources."""
    archive = dict(files)
    if "io" in doc:
        preset = yaml.safe_load((EXAMPLE / "arm.preset.yaml").read_text())
        assert preset["jointNames"] == doc["joints"]["canonical_order"]
        preset["limits"] = {key: value for key, value in doc["limits"].items() if value is not None}
        hold = doc["behaviors"]["hold"] or {}
        for key in ("kp", "kd"):
            if key in hold:
                preset[key] = [hold[key][name] for name in preset["jointNames"]]
        robot = {"model": "assets/robot.xml", "preset": "arm.preset.yaml",
                 "control_hz": doc["io"]["rates"]["control_hz"]}
        archive[".omo/robot.json"] = json.dumps(robot).encode()
        archive[robot["model"]] = (EXAMPLE / robot["model"]).read_bytes()
        archive[robot["preset"]] = yaml.safe_dump(preset).encode()
        doc = sim2real_document(doc)
    archive["config/sim2real.yaml"] = yaml.safe_dump(doc).encode()
    return list(archive.items())


def write_deployment(folder, doc):
    for name, content in deployment_files(doc):
        path = folder / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    return load_manifest(folder)
