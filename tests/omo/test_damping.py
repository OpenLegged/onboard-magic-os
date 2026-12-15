"""No hardware: actual management flow and ROS adapter against a fictional driver."""

from contextlib import nullcontext
from unittest.mock import Mock

import pytest
import yaml

from omo import authority
from omo._errors import AdapterError, AuthorityError
from omo.adapter import load_manifest, validate_manifest
from omo.real import damping
from omo.real.ros_port import require_output
from tests.omo.conftest import profile_path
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
    doc["limits"]["gains"]["safe_damping"] = 5.
    return doc


def test_dedicated_damping_does_not_raise_policy_gain_limits():
    doc = example()
    profile = validate_manifest(doc)
    require_output(profile, "demo")
    assert profile.document["limits"]["gains"]["kd"]["joint0"] == [0, 1]
    doc["limits"]["gains"]["safe_damping"] = 4.
    with pytest.raises(AdapterError, match="safe_damping"):
        require_output(validate_manifest(doc), "demo")
    del doc["limits"]["gains"]["safe_damping"]
    with pytest.raises(AdapterError, match="limits.gains.kd"):
        require_output(validate_manifest(doc), "demo")


@pytest.mark.parametrize("case", ["complete", "no_receipt", "changed", "manual", "failed", "cancelled", "lost"])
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
            changed["io"]["rates"]["command_hz"] *= 2
            path.write_text(yaml.safe_dump(changed))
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
                assert frame["name"] == ["B", "A"]
                assert frame["position"] == pytest.approx([-.3, .2])
                assert frame["velocity"] == frame["stiffness"] == frame["effort"] == [0., 0.]
                assert frame["damping"] == [5., 5.]
        else:
            assert not frames and not board.running and board.calls == START
            assert result["ended"] == "failed" and not result.get("damping_sent")
            assert result["lifecycle"]["failed"].startswith("on_stop[0]")
            if case in ("lost", "no_receipt"):
                assert not attempts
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
        doc["io"]["freshness"]["max_age_s"] = -.1
    else:
        doc["limits"]["gains"]["safe_damping"] = True
    profile_path(tmp_path).write_text(yaml.safe_dump(doc))
    digest = load_manifest(tmp_path).lifecycle.damping_profile_sha256
    with pytest.raises((AuthorityError, AdapterError)):
        damping._finish_hil(tmp_path, "demo", digest)
    assert not any(isinstance(frame, dict) for frame in ros.calls)


@pytest.mark.parametrize("status", ["old_source", "future_source", "stale_health", "invalid_health"])
def test_zero_measurement_age_keeps_independent_damping_health_checks(ros, monkeypatch, status):
    from omo.real.ros_port import RosPort

    doc = example()
    doc["io"]["freshness"]["max_age_s"] = 0
    if status == "invalid_health":
        doc["protection"]["sender_watchdog"]["health_s"] = 0
        with pytest.raises(AdapterError, match="health_s"):
            damping.require_damping(validate_manifest(doc), "demo")
        return
    profile = validate_manifest(doc)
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
        if status == "old_source":
            assert port.damp(profile.lifecycle.damping)
            assert sum(isinstance(frame, dict) for frame in ros.calls) >= 2
            return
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
    doc["calibration"]["version"] = None
    fields = doc["io"]["joint_state"]["fields"]
    del fields["device_ok"], fields["manual_takeover"]
    if status in ("fault", "invalid", "missing"):
        fields["device_ok"] = "status"
        if status != "missing":
            ros.pair["joint_state"]["status"] = False if status == "fault" else 1
    elif status == "takeover":
        fields["manual_takeover"] = "manual"
        ros.manual = True
    profile_path(tmp_path).write_text(yaml.safe_dump(doc))
    digest = load_manifest(tmp_path).lifecycle.damping_profile_sha256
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
    profile = validate_manifest(doc).for_live("demo")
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
