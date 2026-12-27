"""Optional offline migration acceptance, using real wheels and loopback only."""
from __future__ import annotations

import json
import os
import re
import secrets
import subprocess
import sys
import threading
import time
import venv
from contextlib import closing, contextmanager
from pathlib import Path

import pytest

from scripts import install_release as installer


def test_legacy_upgrade_restart_and_rollback(tmp_path):
    """Run explicitly with the four local paths in docs/install-release.md."""
    paths = ("OMO_TEST_LEGACY", "OMO_TEST_PREVIOUS", "OMO_TEST_WHEEL", "OMO_TEST_WHEELHOUSE")
    if not all(os.environ.get(key) for key in paths):
        pytest.skip("set four OMO_TEST_ paths for offline migration acceptance")
    from botlab.hil.gateway import Gateway
    from botlab.hil.protocol import receive, send
    from botlab.hil.wsstream import connect_gateway
    from websockets.sync.server import serve

    legacy, previous, candidate, dependencies = (
        Path(os.environ[key]).resolve(strict=True) for key in paths
    )
    assert installer.sha256(previous) != installer.sha256(candidate)
    home = tmp_path / "home"
    root = home / ".omo/runtime"
    old = home / "old-sdk"
    state = home / "botlab"
    env = dict(installer.clean_env(), HOME=str(home))
    snapshots = {}
    for name in ("projects/original/controller.py", "agent/identity", "configuration/adapter.yaml",
                 "calibration/offsets.yaml", "logs/previous.log", "agent/gateway-token.env"):
        path = state / name
        path.parent.mkdir(parents=True, exist_ok=True)
        snapshots[path] = f"test: {name}\n".encode()
        path.write_bytes(snapshots[path])

    def run(*cmd, success=True):
        result = subprocess.run(cmd, cwd=home, env=env, capture_output=True, text=True, timeout=120)
        assert (result.returncode == 0) == success, result.stderr
        return result.stdout if success else result.stderr

    def install(wheel, bad=False):
        expected = installer.sha256(wheel) if not bad else "0" * 64
        output = run(sys.executable, installer.__file__, "--root", root, "install", wheel,
                     "--wheelhouse", dependencies, "--sha256", expected,
                     "--wheelhouse-sha256", digest, success=not bad)
        if bad:
            assert "SHA-256 mismatch" in output
            return None
        return json.loads(output)

    venv.EnvBuilder(symlinks=True, with_pip=True).create(old)
    run(old / "bin/python", "-I", "-m", "pip", "--disable-pip-version-check", "install",
        "--no-index", "--only-binary=:all:", "--find-links", dependencies,
        f"{legacy}[gateway,target]")
    legacy_version = run(old / "bin/botlab", "--version")
    digest = run(sys.executable, installer.__file__, "digest", dependencies).strip()
    token = secrets.token_hex(20)
    gateway = Gateway(token)
    server = serve(gateway.handler, "127.0.0.1", 0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()

    @contextmanager
    def controller(prefix):
        # Force local transport even if the migration host has ROS installed.
        command = [prefix / "bin/python", "-I", "-c",
                   "from omo.ros.serve import run; run(('127.0.0.1', 0), local=True, device='test')"]
        log = tmp_path / "service.log"
        with log.open("w") as out, subprocess.Popen(
            command, cwd=home, env=dict(env, BOTLAB_HIL_GATEWAY_TOKEN=token), stdout=out,
        ) as process:
            try:
                deadline = time.monotonic() + 10
                while not (endpoint := re.search(r"ws://127\.0\.0\.1:\d+", log.read_text())):
                    assert process.poll() is None and time.monotonic() < deadline
                    time.sleep(0.02)
                with closing(connect_gateway(endpoint[0], "device", "test", token)) as stream:
                    stream.settimeout(5)
                    send(stream, {"op": "hello"})
                    device = receive(stream)["device"]
                    assert device["protocol"] == 2 and device["pipes"] == ["omo"]
                    assert device["execution_kind"] == "controller" and device["backend"] == "omo"
                    send(stream, {"op": "pipe.open", "name": "omo"})
                    assert receive(stream)["pipe"] == "omo"
                    yield
                    assert process.poll() is None
            finally:
                process.terminate()
                process.wait(timeout=5)

    @contextmanager
    def service(prefix):
        assert not gateway.agents
        # An external botlab-python also installs botlab-agent. Select the
        # board endpoint by recorded release capabilities, not script presence.
        if prefix != old and json.loads((prefix / "release.json").read_text())["runtime"].get("controller_gateway") == 2:
            with controller(prefix):
                yield
            return
        command = [prefix / "bin/botlab-agent", "connect", "--root", state, "--device", "test",
                   "--gateway", f"ws://127.0.0.1:{server.socket.getsockname()[1]}",
                   "--retry-interval", "0"]
        if prefix != old:
            command.extend(["--pipe", "omo=127.0.0.1:8766"])
        with subprocess.Popen(command, cwd=home, env=dict(env, BOTLAB_HIL_TOKEN=token)) as process:
            try:
                deadline = time.monotonic() + 10
                while "test" not in gateway.agents:
                    assert process.poll() is None and time.monotonic() < deadline
                    time.sleep(0.02)
                registered = gateway.agents["test"]
                yield
                assert process.poll() is None and gateway.agents == {"test": registered}
            finally:
                process.terminate()
                process.wait(timeout=5)
                deadline = time.monotonic() + 5
                while gateway.agents and time.monotonic() < deadline:
                    time.sleep(0.02)
                assert not gateway.agents

    try:
        current = root / "current"
        with service(old):
            first = install(previous)
            assert first["changed"]
        with service(current):
            second = install(candidate)
            assert second["changed"] and second["current"] != first["current"]
        assert (current / "bin/botlab-agent").exists()
        assert (current / "bin/botlab-hil-gateway").exists()
        assert json.loads((current / "release.json").read_text())["runtime"]["controller_gateway"] == 2
        with service(current):
            assert not install(candidate)["changed"]
            install(candidate, bad=True)
            assert current.resolve() == Path(second["current"])
        with service(current):
            restored = json.loads(run(sys.executable, installer.__file__, "--root", root, "rollback"))
            assert restored["current"] == first["current"]
        with service(current):
            assert current.resolve() == Path(first["current"])
        with service(old):
            assert run(old / "bin/botlab", "--version") == legacy_version
        for path, contents in snapshots.items():
            assert path.read_bytes() == contents
    finally:
        server.shutdown()
        thread.join(timeout=5)
