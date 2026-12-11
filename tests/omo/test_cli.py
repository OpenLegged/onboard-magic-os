"""``python -m omo``: the check and sim commands and their exit statuses."""
import json
import os
import socket
import subprocess
import sys
import time

import pytest
import yaml

from omo._cli import main
from tests.omo.conftest import Q1, ROOT, TEMPLATE, complete_document, remove_field


def write_manifest(directory, document) -> str:
    (directory / "adapter.yaml").write_text(yaml.safe_dump(document), encoding="utf-8")
    return str(directory)


def test_check_lists_the_pending_fields_of_a_template(capsys):
    assert main(["adapter", "check", str(TEMPLATE)]) == 2
    out = capsys.readouterr().out
    assert out.startswith("adapter (pending) (pending) (interface (pending))\nready: no\n")
    assert "pending: ownership.acquire.probe\n" in out


def test_check_passes_a_complete_manifest(tmp_path, capsys):
    assert main(["adapter", "check", write_manifest(tmp_path, complete_document())]) == 0
    assert capsys.readouterr().out == "adapter example 1.0.0 (interface 1)\nready: yes\n"


def test_check_json_names_every_pending_field(capsys):
    assert main(["adapter", "check", str(Q1), "--json"]) == 2
    report = json.loads(capsys.readouterr().out)
    assert report["adapter"] == {"id": "q1", "version": "0.0.0", "interface_version": 1}
    assert report["ready"] is False
    assert "ownership.vendor_writers[1].active_if" in report["pending"]


def test_check_fails_naming_the_offending_field(tmp_path, capsys):
    document = complete_document()
    remove_field(document, "ownership.acquire.probe")
    assert main(["adapter", "check", write_manifest(tmp_path, document)]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert captured.err == (
        "omo: error: ownership.acquire.probe: missing; give a value, or null while it is unverified\n"
    )


def test_module_entry_point_runs_the_cli():
    env = {**os.environ, "PYTHONPATH": str(ROOT / "src")}
    done = subprocess.run(
        [sys.executable, "-m", "omo", "adapter", "check", str(Q1)],
        env=env, capture_output=True, text=True,
    )
    assert done.returncode == 2
    assert done.stdout.startswith("adapter q1 0.0.0 (interface 1)\nready: no\n")
    assert done.stderr == ""


def arm_project(directory, **options) -> str:
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    from tests.omo.conftest import write_arm_project

    return str(write_arm_project(directory, **options))


def test_sim_runs_a_project_through_the_chain(tmp_path, capsys):
    assert main(["sim", arm_project(tmp_path / "arm"), "--seconds", "0.1"]) == 0
    out = capsys.readouterr().out
    assert out.startswith(
        "OMO arm: 2 joints (joint0, joint1), control 50 Hz, physics 200 Hz\n"
    )
    assert "ran 0.1 s: 5 control steps, 5 commands accepted, 0 refused\nhost: standby\n" in out
    assert "joints: joint0=" in out


def test_sim_reports_a_fault_with_a_non_zero_status(tmp_path, capsys):
    project = arm_project(tmp_path / "arm", ctrlrange=' ctrlrange="-3 3"')
    assert main(["sim", project, "--seconds", "0.1"]) == 1
    out = capsys.readouterr().out
    assert "host: fault — command 1 was refused: joint 'joint0': the torque range [-5, 5] is wider than the effort range [-3, 3]\n" in out


def test_sim_reports_a_project_that_cannot_be_opened(tmp_path, capsys):
    assert main(["sim", str(tmp_path / "missing")]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "omo: error: project directory not found:" in captured.err


def free_port() -> int:
    with socket.socket() as spare:
        spare.bind(("127.0.0.1", 0))
        return spare.getsockname()[1]


def test_wire_host_drives_wire_sim_from_another_process_in_lockstep(tmp_path, capsys):
    project = arm_project(tmp_path / "arm")
    address = f"127.0.0.1:{free_port()}"
    env = {**os.environ, "PYTHONPATH": str(ROOT / "src")}
    # -u: its lines reach a pipe as they are printed
    sim = subprocess.Popen(
        [sys.executable, "-u", "-m", "omo", "wire", "sim", project, "--listen", address, "--pace", "frame"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    try:
        deadline = time.monotonic() + 15
        while True:  # the robot is up once it takes a connection — one that goes again right here
            try:
                socket.create_connection(("127.0.0.1", int(address.split(":")[1])), timeout=0.2).close()
                break
            except OSError:
                assert sim.poll() is None
                assert time.monotonic() < deadline, "the simulated robot did not come up"
                time.sleep(0.02)
        assert main(["wire", "host", project, "--to", address, "--seconds", "0.1"]) == 0
        out = capsys.readouterr().out
    finally:
        sim.terminate()
        said, _ = sim.communicate(timeout=5)

    assert said.startswith(
        "OMO arm: 2 joints (joint0, joint1), control period 20 ms\n"
        f"waiting for a host on {address}; one control period per control frame, in lockstep\n"
    )
    assert out.startswith(
        "OMO arm: 2 joints (joint0, joint1), control 50 Hz, physics 200 Hz\n"
    )
    assert f"adapter: sim at {address}\n" in out
    assert "ran 0.1 s: 5 control steps, 5 commands accepted, 0 refused\nhost: standby\n" in out
    # the chain in one process ends at the same place
    assert main(["sim", project, "--seconds", "0.1"]) == 0
    together = capsys.readouterr().out
    assert out[out.index("joints:"):] == together[together.index("joints:"):]


def test_wire_host_says_when_the_adapter_cannot_be_reached(tmp_path, capsys):
    project = arm_project(tmp_path / "arm")
    assert main(["wire", "host", project, "--to", "127.0.0.1:1"]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert captured.err.startswith("omo: error: cannot reach 127.0.0.1:1: ")
    assert main(["wire", "host", project, "--to", "nowhere"]) == 1
    assert capsys.readouterr().err == "omo: error: 'nowhere' is not a host:port\n"


def test_the_ros_commands_say_when_ros_is_missing(monkeypatch, capsys, tmp_path):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    commands = (
        ("host", str(tmp_path / "missing")),
        ("sim", str(tmp_path / "missing")),
        ("relay", "--to", "127.0.0.1:1"),
        ("serve", "--listen", "127.0.0.1:1"),
    )
    for command in commands:
        assert main(["ros", *command]) == 1
        captured = capsys.readouterr()
        assert captured.out == ""
        assert captured.err.startswith("omo: error: ROS 2 is not available to this interpreter")
