"""Optional offline migration acceptance, using real wheels and loopback only."""
from __future__ import annotations

import json
import os
import secrets
import subprocess
import sys
import threading
import time
import venv
from contextlib import contextmanager
from pathlib import Path

import pytest

from scripts import install_release as installer


def test_legacy_upgrade_restart_and_rollback(tmp_path):
    """Run explicitly with the four local paths in docs/install-release.md."""
    paths = ("OMO_TEST_LEGACY", "OMO_TEST_PREVIOUS", "OMO_TEST_WHEEL", "OMO_TEST_WHEELHOUSE")
    if not all(os.environ.get(key) for key in paths):
        pytest.skip("set four OMO_TEST_ paths for offline migration acceptance")
    from botlab.hil.gateway import Gateway
    from websockets.sync.server import serve

    legacy, previous, candidate, dependencies = (
        Path(os.environ[key]).resolve(strict=True) for key in paths
    )
    assert installer.sha256(previous) != installer.sha256(candidate)
    home = tmp_path / "home"
    root = home / ".omo/runtime"
    old = home / "old-sdk"
    state = home / "botlab"
    env = installer.clean_env() | {"HOME": str(home)}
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

    venv.EnvBuilder(with_pip=True).create(old)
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
    def agent(prefix):
        assert not gateway.agents
        if prefix == old:
            command = [prefix / "bin/botlab-agent", "connect"]
        else:
            # OMO's agent carries byte pipes; botlab-agent is botlab-python's.
            command = [prefix / "bin/python", "-I", "-m", "omo.hil.agent", "connect",
                       "--pipe", "omo=127.0.0.1:8766"]
        command.extend(["--root", state, "--device", "test",
                        "--gateway", f"ws://127.0.0.1:{server.socket.getsockname()[1]}",
                        "--retry-interval", "0"])
        with subprocess.Popen(command, cwd=home, env=env | {"BOTLAB_HIL_TOKEN": token}) as process:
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
        with agent(old):
            first = install(previous)
            assert first["changed"]
        with agent(current):
            second = install(candidate)
            assert second["changed"] and second["current"] != first["current"]
        with agent(current):
            assert not install(candidate)["changed"]
            install(candidate, bad=True)
            assert current.resolve() == Path(second["current"])
        with agent(current):
            restored = json.loads(run(sys.executable, installer.__file__, "--root", root, "rollback"))
            assert restored["current"] == first["current"]
        with agent(current):
            assert current.resolve() == Path(first["current"])
        with agent(old):
            assert run(old / "bin/botlab", "--version") == legacy_version
        for path, contents in snapshots.items():
            assert path.read_bytes() == contents
    finally:
        server.shutdown()
        thread.join(timeout=5)
