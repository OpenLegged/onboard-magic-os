"""``python -m omo``: the check and sim commands and their exit statuses."""
import importlib.util
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest
import yaml

from omo import manage
from omo._cli import build_parser, main
from omo.adapter import load_manifest
from tests.omo.conftest import (
    EXAMPLE,
    ROOT,
    TEMPLATE,
    hide_ros,
    profile_path,
    remove_field,
)


@pytest.mark.parametrize("action", ["start", "status", "token"])
def test_board_command_requires_managed_install(tmp_path, monkeypatch, capsys, action):
    monkeypatch.setenv("HOME", str(tmp_path))
    assert main([action]) == 1
    assert "step 1" in capsys.readouterr().err
    assert not (tmp_path / ".omo").exists()


@pytest.mark.skipif(os.name != "posix", reason="managed board installations use symlinks")
@pytest.mark.parametrize("argv", [["start"], ["start", "--autostart"], ["status"], ["token"]])
def test_board_command_uses_installed_interpreter_and_keeps_exit_status(tmp_path, monkeypatch, capfd, argv):
    home = tmp_path / "board home"
    root = home / ".omo/runtime"
    python = root / "current/bin/python"
    python.parent.mkdir(parents=True)
    python.symlink_to(sys.executable)
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    (root / "board_services.py").write_text(
        "import json, sys\n"
        "assert sys.flags.isolated\n"
        "print(json.dumps(sys.argv[1:]))\n"
        "sys.exit(7)\n"
    )
    with pytest.raises(SystemExit) as help_exit:
        main([argv[0], "--help"])
    assert help_exit.value.code == 0
    help_text = capfd.readouterr().out
    assert f"omo {argv[0]}" in help_text
    assert ("--autostart" in help_text) == (argv[0] == "start")
    assert main(argv) == 7
    assert json.loads(capfd.readouterr().out) == argv


def write_manifest(directory, document) -> str:
    profile_path(directory).write_text(yaml.safe_dump(document), encoding="utf-8")
    return str(directory)


def test_check_lists_the_pending_fields_of_a_template(tmp_path, capsys):
    shutil.copytree(EXAMPLE, tmp_path, dirs_exist_ok=True)
    path = write_manifest(tmp_path, yaml.safe_load(TEMPLATE.read_text()))
    assert main(["adapter", "check", path]) == 2
    out = capsys.readouterr().out
    assert "pending: calibration" in out and "sender_watchdog" not in out


def test_check_passes_a_complete_manifest(capsys):
    assert main(["adapter", "check", str(EXAMPLE)]) == 0
    profile = load_manifest(EXAMPLE)
    assert capsys.readouterr().out == f"adapter {profile.id} {profile.version} (interface 1)\nready: yes\n"


def test_check_json_names_every_pending_field(tmp_path, capsys):
    shutil.copytree(EXAMPLE, tmp_path, dirs_exist_ok=True)
    document = yaml.safe_load(profile_path(tmp_path).read_text())
    del document["io"]["outputs"]
    document["calibration"]["imu"]["sensor_to_body_wxyz"] = None
    assert main(["adapter", "check", write_manifest(tmp_path, document), "--json"]) == 2
    report = json.loads(capsys.readouterr().out)
    assert report["adapter"] == load_manifest(tmp_path).document["adapter"]
    assert report["ready"] is False
    assert "io.outputs" in report["pending"]
    assert "calibration.imu.sensor_to_body_wxyz" in report["pending"]


def test_check_fails_naming_the_offending_field(tmp_path, capsys):
    shutil.copytree(EXAMPLE, tmp_path, dirs_exist_ok=True)
    document = yaml.safe_load(profile_path(tmp_path).read_text())
    remove_field(document, "lifecycle.on_start")
    assert main(["adapter", "check", write_manifest(tmp_path, document)]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "lifecycle.on_start: missing, use [] for no steps" in captured.err


@pytest.mark.parametrize("command", [["wire", "host", "example", "--to", "localhost:1"], ["ros", "host", "example"]])
def test_remote_host_duration(command):
    parser = build_parser()
    assert parser.parse_args(command).seconds == 2.0
    assert parser.parse_args([*command, "--until-stopped"]).seconds is None
    with pytest.raises(SystemExit):
        parser.parse_args([*command, "--seconds", "2", "--until-stopped"])


def test_module_entry_point_runs_the_cli():
    env = {**os.environ, "PYTHONPATH": str(ROOT / "src")}
    done = subprocess.run(
        [sys.executable, "-m", "omo", "adapter", "check", str(EXAMPLE)],
        env=env, capture_output=True, text=True,
    )
    assert done.returncode == 0
    assert done.stdout.endswith("(interface 1)\nready: yes\n")
    # The arm preset deliberately bounds both joints even though the MJCF
    # has no mechanical stops. This diagnostic must not affect CLI output.
    if importlib.util.find_spec("mujoco") is None:
        assert done.stderr == ""
    else:
        assert re.fullmatch(
            r"[^\n]+: UserWarning: arm\.preset\.yaml: limits\.position differs from MJCF for joint0, joint1, "
            r"using preset\. MJCF constraints still apply\.\n  [^\n]+\n", done.stderr,
        )


def test_replay_uses_the_project_containing_the_named_profile(tmp_path, capsys):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    from shutil import copytree

    project = copytree(EXAMPLE, tmp_path / "project")
    profile = project / "config" / "sim2real.yaml"
    (project / "config" / "main.py").write_text("raise AssertionError('wrong project')")
    for path in (project, profile):
        args = ["adapter", "replay", str(path), str(project / "recording.json"),
                "--device-id", "demo", "--json", "--compute"]
        assert main(args) == 0
        report = json.loads(capsys.readouterr().out)
        assert report["calibration_version"] == load_manifest(project).calibration["version"]
        assert report["proposals"] and not report["output_enabled"]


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
    assert 'omo-result: {"stop_confirmed": true, "released": true}' in out
    # What the run cost on the host's clock: every step counted, the late ones by name of their yardstick.
    assert re.search(
        r"^timings: 5 steps, 20\.0 ms each by the project; step to step .+; "
        r"state to command median [0-9.]+ / p99 [0-9.]+ / max [0-9.]+ ms, 0 over 20\.0 ms; "
        r"command to receipt median [0-9.]+ / p99 [0-9.]+ / max [0-9.]+ ms$",
        out,
        re.M,
    )
    assert out.rstrip("\n").split("\n")[-1].startswith("timings: ")


def test_sim_reports_a_static_limit_conflict_with_a_non_zero_status(tmp_path, capsys):
    project = arm_project(tmp_path / "arm", ctrlrange=' ctrlrange="-3 3"')
    assert main(["sim", project, "--seconds", "0.1"]) == 1
    out = capsys.readouterr().err
    assert "cannot start while the host is not_ready: joint 'joint0': the torque range [-5, 5] is wider than the effort range [-3, 3]\n" in out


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
    # Assert the CLI's stdout verbatim. Leave native runtime diagnostics on
    # stderr so pytest can report them separately on headless CI machines.
    sim = subprocess.Popen(
        [sys.executable, "-u", "-m", "omo", "wire", "sim", project, "--listen", address, "--pace", "frame"],
        env=env, stdout=subprocess.PIPE, text=True,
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
    assert main(["sim", project, "--seconds", "0.1"]) == 0
    together = capsys.readouterr().out
    # The endpoints agree on the final joint state. Only the local adapter
    # has released the session at this point.
    assert out[out.index("joints:") : out.index("omo-result:")] == together[
        together.index("joints:") : together.index("omo-result:")
    ]
    assert 'omo-result: {"stop_confirmed": true, "released": false}' in out
    assert 'omo-result: {"stop_confirmed": true, "released": true}' in together


def a_host_process(project: str, address: str, *options: str) -> subprocess.Popen:
    """``omo wire host`` as the service starts it — through the keeper's guard,
    so that it takes an interrupt whatever this test process does with one —
    its lines reaching the pipe as they are printed."""
    return subprocess.Popen(
        [sys.executable, "-c", manage._ORPHAN_GUARD, sys.executable, "-u", "-m", "omo", "wire", "host",
         project, "--to", address, *options],
        env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )


def end(*processes) -> None:
    for process in processes:
        if process is not None and process.poll() is None:
            process.kill()


@pytest.mark.parametrize("duration", [("--seconds", "3"), ("--until-stopped",)])
def test_an_interrupted_wire_host_sends_its_stop_frame_and_says_how_the_run_ended(tmp_path, duration):
    project = arm_project(tmp_path / "arm")
    address = f"127.0.0.1:{free_port()}"
    # -u: its lines reach a pipe as they are printed
    sim = subprocess.Popen(
        [sys.executable, "-u", "-m", "omo", "wire", "sim", project, "--listen", address, "--pace", "period"],
        env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    host = None
    said: list[str] = []
    try:
        deadline = time.monotonic() + 20
        while True:  # the robot is up once it takes a connection
            try:
                socket.create_connection(("127.0.0.1", int(address.split(":")[1])), timeout=0.2).close()
                break
            except OSError:
                assert sim.poll() is None
                assert time.monotonic() < deadline, "the simulated robot did not come up"
                time.sleep(0.02)
        host = a_host_process(project, address, *duration)
        threading.Thread(target=lambda: said.extend(host.stdout), daemon=True).start()
        deadline = time.monotonic() + 20
        while "adapter: sim at" not in "".join(said):
            assert host.poll() is None, "".join(said)
            assert time.monotonic() < deadline, "the host did not start"
            time.sleep(0.02)
        time.sleep(0.5)  # interrupt while the host is actively controlling the simulation
        host.send_signal(signal.SIGINT)
        try:
            host.wait(timeout=20)
        except subprocess.TimeoutExpired as error:
            raise AssertionError("the host did not take the interrupt: " + "".join(said)) from error
    finally:
        end(host, sim)
    out = "".join(said)
    assert host.returncode == 130, out
    assert "Traceback" not in out
    ran = re.search(r"^ran ([0-9.]+) s: (\d+) control steps, (\d+) commands accepted, 0 refused$", out, re.M)
    assert ran and 0 < float(ran.group(1)) < 3, out  # early, and said so
    steps, accepted = int(ran.group(2)), int(ran.group(3))
    assert accepted > 0 and steps - accepted in (0, 1), out  # the interrupt may have cut a step
    assert "host: standby — stopped by an interrupt\njoints: joint0=" in out


def test_an_interrupt_while_the_host_is_still_opening_is_taken_as_such(tmp_path):
    project = arm_project(tmp_path / "arm")
    with socket.socket() as silent:  # a stream that says nothing: the host waits on the robot
        silent.bind(("127.0.0.1", 0))
        silent.listen(1)
        silent.settimeout(20)
        host = a_host_process(project, f"127.0.0.1:{silent.getsockname()[1]}", "--timeout", "30")
        connection = None
        try:
            # It has dialled, and now waits for the robot's description — on a stream kept open.
            connection, _ = silent.accept()
            host.send_signal(signal.SIGINT)
            try:
                host.wait(timeout=20)
            except subprocess.TimeoutExpired as error:
                raise AssertionError("the host did not take the interrupt") from error
        finally:
            end(host)
            if connection is not None:
                connection.close()
    out, _ = host.communicate()
    # Nothing was commanded, so there was nothing to stop: said so, and no traceback.
    assert host.returncode == 130, out
    assert out == "host: opening — stopped by an interrupt\n"


def test_wire_host_says_when_the_adapter_cannot_be_reached(tmp_path, capsys):
    project = arm_project(tmp_path / "arm")
    assert main(["wire", "host", project, "--to", "127.0.0.1:1"]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert captured.err.startswith("omo: error: cannot reach 127.0.0.1:1: ")
    assert main(["wire", "host", project, "--to", "nowhere"]) == 1
    assert capsys.readouterr().err == "omo: error: 'nowhere' is not a host:port\n"


def test_the_ros_commands_say_when_ros_is_missing(monkeypatch, capsys, tmp_path):
    hide_ros(monkeypatch)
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
