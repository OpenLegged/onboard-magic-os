"""No hardware: actual management flow and ROS adapter against a fictional driver."""

import hashlib
import json
from contextlib import nullcontext
from dataclasses import replace
from unittest.mock import Mock

import pytest
import yaml

from omo import authority
from omo._errors import AdapterError, AuthorityError, ManifestError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile
from omo.real import damping
from omo.real.ros_port import require_output
from tests.omo.conftest import profile_path
from tests.omo.deployment_fixture import write_deployment
from tests.omo.test_authority import BOTH, START, Board
from tests.omo.test_live import _damping
from tests.omo.test_manage import Managed, a_host
from tests.omo.test_manage_ownership import deploy
from tests.omo.test_ros_port import _profile
from tests.omo.test_ros_port import ros as ros


def example():
    doc = _damping(_profile().document)
    doc["lifecycle"]["on_stop"].pop()  # Always start policy_runtime only, even when initially off.
    doc["lifecycle"]["on_stop"][0]["kd"] = 5.
    return doc


def test_dedicated_damping_does_not_raise_policy_gain_limits(tmp_path):
    doc = example()
    profile = write_deployment(tmp_path, doc)
    require_output(profile, "demo")
    assert profile.document["limits"]["gains"]["kd"]["joint0"] == [0, 1]
    assert profile.lifecycle.damping.kd == 5
    old_digest = profile.lifecycle.damping_profile_sha256
    unbound = replace(profile.lifecycle, damping_profile_sha256=None)
    with pytest.raises(AdapterError, match="bound device profile"):
        require_output(replace(profile, lifecycle=unbound), "demo")
    doc["lifecycle"]["on_stop"][0]["kd"] = 4.
    assert old_digest != write_deployment(tmp_path, doc).lifecycle.damping_profile_sha256
    doc["limits"]["gains"] = None
    assert require_output(write_deployment(tmp_path, doc), "demo").lifecycle.damping.kd == 4


def test_legacy_damping_cap_still_has_to_match_lifecycle(tmp_path):
    doc = example()
    doc["limits"]["gains"]["safe_damping"] = 5.
    with pytest.warns(UserWarning, match="safe_damping"):
        require_output(write_deployment(tmp_path, doc), "demo")
    doc["limits"]["gains"]["safe_damping"] = 4.
    with pytest.raises(AdapterError, match="safe_damping"):
        require_output(write_deployment(tmp_path, doc), "demo")
    del doc["limits"]["gains"]["safe_damping"]
    doc["limits"]["gains"]["kp"]["joint0"][0] = 1
    with pytest.raises(AdapterError, match="limits.gains.kp"):
        require_output(write_deployment(tmp_path, doc), "demo")


def test_version_two_deployment_only_takes_damping_from_lifecycle(tmp_path):
    write_deployment(tmp_path, example())
    path = tmp_path / "arm.preset.yaml"
    preset = yaml.safe_load(path.read_text())
    preset["presetVersion"] = 2
    path.write_text(yaml.safe_dump(preset))
    assert require_output(load_manifest(tmp_path), "demo").lifecycle.damping.kd == 5.
    preset["limits"]["gains"]["safe_damping"] = 5.
    path.write_text(yaml.safe_dump(preset))
    with pytest.raises(ManifestError, match="safe_damping.*lifecycle"):
        load_manifest(tmp_path)


@pytest.mark.parametrize("legacy", [True, False])
def test_existing_damping_approval_survives_only_with_the_same_legacy_constraint(tmp_path, legacy):
    doc = example()
    if legacy:
        doc["limits"]["gains"]["safe_damping"] = 5.
    profile = write_deployment(tmp_path, doc)
    old_payload = {"sim2real": yaml.safe_load(profile_path(tmp_path).read_text()),
                   "resolved": profile.document, "hold_gains": profile.control.preset_gains}
    old = json.dumps(old_payload, sort_keys=True, separators=(",", ":"), allow_nan=False)
    same = profile.lifecycle.damping_profile_sha256 == hashlib.sha256(old.encode()).hexdigest()
    assert same is legacy


@pytest.mark.parametrize("case", [
    "complete", "no_receipt", "changed", "preset_changed", "model_changed", "manual", "failed", "cancelled", "lost",
])
def test_hil_damping_sequence_and_failures(tmp_path, monkeypatch, ros, case):
    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board()
    monkeypatch.setattr(authority, "run_command", board.runner)
    channel = Mock()
    channel.attach.return_value = nullcontext()
    script = """import time
time.sleep(0.08)
print('omo-result: {"released":false,"stop_confirmed":true}')
"""
    if case == "no_receipt":
        script = "pass"
    page = Managed(tmp_path, channel=channel, device="demo", command=a_host(script))
    page.connect()
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    attempts = []

    def fake_process(folder, device, plan, env):
        assert board.calls == START and not board.running
        attempts.append(plan)
        if case == "changed":
            path = profile_path(folder)
            changed = yaml.safe_load(path.read_text())
            changed["io"]["command_hz"] *= 2
            path.write_text(yaml.safe_dump(changed))
        elif case == "preset_changed":
            path = folder / "arm.preset.yaml"
            changed = yaml.safe_load(path.read_text())
            changed["kp"][0] += 1
            path.write_text(yaml.safe_dump(changed))
        elif case == "model_changed":
            path = folder / "assets/robot.xml"
            path.write_bytes(path.read_bytes() + b"\n")
        ros.manual = case == "manual"
        if case == "failed":
            return False
        damping._finish_hil(folder, device, plan.damping_profile_sha256)
        assert ros.calls[-1] == "destroy"
        return True

    monkeypatch.setattr(damping, "run_hil_damping", fake_process)
    try:
        args = deploy(page, example(), True)
        if case == "cancelled":
            page.keeper._command = lambda *_: ["/no/such/controller"]
        reply = page.ask("start", **args)
        if case == "cancelled":
            assert not reply["ok"] and not attempts and board.calls == START
            return
        assert reply["ok"]
        if case == "lost":
            monkeypatch.setattr(page.bus, "paired_browser", lambda conn: False)
        result = page.hear("run.ended")["run"]
        frames = [frame for frame in ros.calls if isinstance(frame, dict)]
        if case == "complete":
            assert result["ended"] == "finished" and result["damping_sent"] is True
            assert result["lifecycle"] == dict(on_start=2, on_stop=2, failed=None)
            assert board.calls == [*START, ("up", BOTH[1])] and board.running == {BOTH[1]}
            assert len(frames) >= 2 and len(attempts) == 1
            for frame in frames:
                assert frame["name"] == ["A", "B"]
                assert frame["position"] == pytest.approx([.2, -.3])
                assert frame["velocity"] == frame["stiffness"] == frame["effort"] == [0., 0.]
                assert frame["damping"] == [5., 5.]
        else:
            assert not frames and not board.running and board.calls == START
            assert result["ended"] == "failed" and not result.get("damping_sent")
            assert result["lifecycle"]["failed"].startswith("on_stop[0]")
            if case in ("lost", "no_receipt"):
                assert not attempts
            elif case in ("changed", "preset_changed", "model_changed"):
                assert len(attempts) == 1 and "Damping profile changed since approval" in result["lifecycle"]["failed"]
    finally:
        page.close()


@pytest.mark.parametrize("change", ["takeover", "effort", "rate", "timing", "gain"])
def test_no_publish_on_invalid_feedback_or_configuration(tmp_path, ros, change):
    doc = example()
    if change == "takeover":
        ros.manual = True
    elif change == "effort":
        ros.pair["joint_state"]["velocity"] = [3., 0.]
    elif change == "rate":
        doc["lifecycle"]["on_stop"][0]["duration_s"] = .001
    elif change == "timing":
        doc["protection"]["sender_watchdog"]["health_s"] = 1e-9
    else:
        doc["limits"]["gains"]["safe_damping"] = True
    if change == "gain":
        with pytest.raises(ManifestError, match="safe_damping"):
            write_deployment(tmp_path, doc)
    else:
        digest = write_deployment(tmp_path, doc).lifecycle.damping_profile_sha256
        with pytest.raises((AuthorityError, AdapterError)):
            damping._finish_hil(tmp_path, "demo", digest)
    assert not any(isinstance(frame, dict) for frame in ros.calls)


@pytest.mark.parametrize("status", ["old_source", "future_source", "stale_health", "invalid_health"])
def test_damping_has_independent_health_checks(ros, monkeypatch, status):
    from omo.real.ros_port import RosPort

    doc = example()
    if status == "invalid_health":
        doc["protection"]["sender_watchdog"]["health_s"] = 0
        with pytest.raises(AdapterError, match="health_s"):
            damping.require_damping(_validate_profile(doc), "demo")
        return
    profile = _validate_profile(doc)
    with RosPort(profile, "demo", damping_only=True) as port:
        port.inspect_health()
        snapshot = port._snapshot

        def read(**options):
            latest, raw = snapshot(**options)
            received, stamp, message, seq = latest["joint_state"]
            if status == "stale_health":
                latest["joint_state"] = received - 1, stamp, message, seq
            source = stamp * 1e-9 + (1 if status == "future_source" else -1)
            raw["joint_state"] = dict(raw["joint_state"], header={"stamp": source})
            return latest, raw

        monkeypatch.setattr(port, "_snapshot", read)
        with pytest.raises(AuthorityError, match="future measurement|sender health deadline"):
            port.damp(profile.lifecycle.damping)
        assert not any(isinstance(frame, dict) for frame in ros.calls)


@pytest.mark.parametrize("status", ["none", "fault", "invalid", "takeover", "missing"])
def test_damping_uses_only_mapped_joint_feedback(tmp_path, ros, status):
    """A pending IMU and missing position calibration do not affect a passive damper."""
    doc = example()
    doc["io"].update(clocks=None, freshness=None)
    doc["io"]["qos"]["imu"] = None
    doc["protection"]["sender_watchdog"] = None
    doc["protection"]["hal_or_hardware_watchdog"] = None
    doc["calibration"] = {"device_id": "demo"}
    fields = doc["io"]["joint_state"]["fields"]
    del fields["device_ok"], fields["manual_takeover"]
    if status in ("fault", "invalid", "missing"):
        fields["device_ok"] = "status"
        if status != "missing":
            ros.pair["joint_state"]["status"] = False if status == "fault" else 1
    elif status == "takeover":
        fields["manual_takeover"] = "manual"
        ros.manual = True
    profile = write_deployment(tmp_path, doc)
    assert profile.calibration is None
    with pytest.raises(AdapterError, match="does not match the paired device"):
        damping.require_damping(profile, "other")
    digest = profile.lifecycle.damping_profile_sha256
    if status == "none":
        damping._finish_hil(tmp_path, "demo", digest)
        assert "/bench/imu" not in ros.callbacks
        assert ros.calls[-1] == "destroy"
        assert sum(isinstance(frame, dict) for frame in ros.calls) >= 2
    else:
        with pytest.raises((AdapterError, AuthorityError)):
            damping._finish_hil(tmp_path, "demo", digest)
        assert not any(isinstance(frame, dict) for frame in ros.calls)


@pytest.mark.parametrize("status", ["repeat", "stale", "takeover"])
def test_stream_handoff_keeps_original_joint_receipt_during_damping(ros, monkeypatch, status):
    from omo.real.ros_port import RosPort

    doc = example()
    doc["io"]["clocks"] = None
    doc["io"]["joint_state"]["fields"]["publish_stamp"] = "header.stamp"
    profile = _validate_profile(doc).for_live("demo")
    with RosPort(profile, "demo", damping_only=True) as port:
        port.inspect_health()
        latest, raw = port._snapshot(joints_only=True)
        received, stamp, _, seq = latest["joint_state"]
        joint = raw["joint_state"]
        entry = (received - (1. if status == "stale" else 0.), stamp, joint, seq)
        port._adopt_feedback((entry, None))

        def repeated(**options):
            msg = dict(joint, position=[0., 0.], manual=status == "takeover")
            return {"joint_state": (received, stamp, msg, seq + 1)}, {"joint_state": msg}

        monkeypatch.setattr(port, "_snapshot", repeated)
        if status == "repeat":
            assert port.damp(profile.lifecycle.damping)
            assert ros.calls[-1]["position"] == pytest.approx([-.3, .2])
        else:
            reason = "manual takeover" if status == "takeover" else "sender health deadline"
            with pytest.raises(AuthorityError, match=reason):
                port.damp(profile.lifecycle.damping)
            assert not any(isinstance(frame, dict) for frame in ros.calls)
