"""``python -m omo.hil.agent``: the board's resident agent with byte pipes, and
what its state adds to botlab-python's ``AgentState``."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest
from botlab.hil.protocol import HilError

from botlab.hil import service
from omo.hil import agent as agent_module
from omo.hil.agent import main as agent_main
from omo.hil.store import ControllerStore

from .gateway_support import EchoBackend

GATEWAY = "ws://127.0.0.1:50060"


class FakeLogin:
    """Records systemctl/loginctl invocations; simulates their outcomes."""

    def __init__(self, home: Path):
        self.home = home
        self.linger = "no"
        self.calls = []

    def run(self, argv, **kwargs):
        self.calls.append(argv)
        return subprocess.CompletedProcess(argv, 0, "", "")

    def check_output(self, argv, **kwargs):
        self.calls.append(argv)
        if argv[:2] == ["loginctl", "enable-linger"]:
            self.linger = "yes"
            return ""
        assert argv[:2] == ["loginctl", "show-user"]
        return self.linger + "\n"


@pytest.fixture
def fake(tmp_path, monkeypatch):
    """Isolated HOME + unit directory with a working fake systemctl."""
    tmp_path = tmp_path.resolve()
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(service, "UNIT_TARGET", tmp_path / ".config/systemd/user")
    fake = FakeLogin(tmp_path)
    monkeypatch.setattr(service.subprocess, "run", fake.run)
    monkeypatch.setattr(service.subprocess, "check_output", fake.check_output)
    monkeypatch.setattr(service.shutil, "which", lambda name: "/usr/bin/systemctl")
    return fake


def _agent_install(fake: FakeLogin, *extra) -> int:
    return agent_main(["install", "--gateway", GATEWAY, "--device", "desk-x5",
                       "--root", str(fake.home / "botlab"), *extra])


def _agent_unit(fake: FakeLogin) -> Path:
    name = "botlab-agent-" + service.unit_hash(str((fake.home / "botlab").resolve())) + ".service"
    return fake.home / ".config/systemd/user" / name


def test_agent_install_carries_pipes_into_the_unit(fake, monkeypatch):
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", "token-1")
    assert _agent_install(fake, "--pipe", "relay=127.0.0.1:7401") == 0
    body = _agent_unit(fake).read_text()
    assert '"--pipe" "relay=127.0.0.1:7401"' in body
    # The unit runs OMO's agent, not botlab-python's: only it has pipes.
    assert '"-m" "omo.hil.agent" "connect"' in body
    # A pipe anywhere but this device is refused before anything is written.
    assert agent_main(["install", "--gateway", GATEWAY, "--device", "desk-x5",
                       "--root", str(fake.home / "elsewhere"),
                       "--pipe", "relay=10.0.0.5:7401"]) == 1
    assert not (fake.home / "elsewhere").exists()


def test_the_agent_opens_the_shared_root_with_the_controller_store(tmp_path):
    """The release root keeps controller deployments too, so the agent must not
    open it with botlab-python's store: that one's garbage collection would
    take every controller archive for an object nobody references."""
    (tmp_path / "stale" / "staging").mkdir(parents=True)
    state = agent_module.BoardAgent(tmp_path / "stale" / "models", EchoBackend(), root=tmp_path)
    assert type(state.store) is ControllerStore
    assert state.store.root == tmp_path.resolve()
    # Only the controller store's own files are on the shared root: the store
    # botlab-python's __init__ builds went to a scratch directory.
    assert {path.name for path in tmp_path.iterdir()} == {
        "projects", "objects", "staging", ".staging-locks", ".projects.lock", "stale",
    }
    assert not list((tmp_path / "stale" / "staging").iterdir())


def test_hello_names_the_pipes_and_the_agent_keeps_the_shared_root(tmp_path):
    first = agent_module.BoardAgent(tmp_path / "models", EchoBackend(), root=tmp_path,
                                    pipes={"sim": ("::1", 7402), "relay": ("127.0.0.1", 7401)})
    device = first.dispatch(object(), {"op": "hello"})["device"]
    assert device["backend"] == "echo"
    assert device["pipes"] == ["relay", "sim"]
    assert device["capabilities"] == {"projects": 1, "deploymentVersions": 1, "stagedDeploy": 1}
    assert first.dispatch(object(), {"op": "projects.list"})["projects"] == []
    bare = agent_module.BoardAgent(tmp_path / "models", EchoBackend(), root=tmp_path)
    assert bare.device()["pipes"] == []
    with pytest.raises(HilError, match="No pipe named 'nope' on this device; it offers: none"):
        bare.dispatch(object(), {"op": "pipe.open", "name": "nope"})
