"""The service compiles the control plan loop. A controller never does."""

import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from omo import control_loop, manage
from omo._errors import OmoError


@pytest.fixture
def installed(monkeypatch, tmp_path):
    monkeypatch.setattr(control_loop, "_failure", None)
    source = tmp_path / "_tape_kernel.py"
    source.write_text("")
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(control_loop.importlib.util, "find_spec", lambda name: SimpleNamespace(origin=str(source)))
    monkeypatch.setattr(control_loop.metadata, "version", lambda name: "0.68.1")
    return source


POPEN = subprocess.Popen


def compiler(monkeypatch, code):
    calls = []

    def fake(command, **options):
        calls.append(command[1:])
        return POPEN([sys.executable, "-c", code], **options)

    monkeypatch.setattr(control_loop.subprocess, "Popen", fake)
    return calls


def test_no_controller_starts_until_the_service_has_compiled_the_loop(installed, monkeypatch):
    calls = compiler(monkeypatch, "")
    with pytest.raises(OmoError, match="restart the OMO service"):
        control_loop.require()
    for _ in range(2):
        assert control_loop.compile_once(threading.Event()) == "omo: the control loop is compiled"
    assert calls == [["-m", "botlab._runtime._tape"]]
    control_loop.require()
    installed.write_text("changed")  # An upgrade has its own cache to fill.
    assert not control_loop.ready()


def test_a_failed_compilation_is_reported_and_tried_again(installed, monkeypatch):
    compiler(monkeypatch, "raise SystemExit('no space left')")
    assert control_loop.compile_once(threading.Event()) == "omo: the control loop is not compiled: no space left"
    with pytest.raises(OmoError, match="no space left"):
        control_loop.require()
    assert not control_loop.ready()
    compiler(monkeypatch, "")
    control_loop.compile_once(threading.Event())
    assert control_loop.ready()


def test_without_numba_nothing_is_compiled(installed, monkeypatch):
    def missing(name):
        raise control_loop.metadata.PackageNotFoundError(name)

    monkeypatch.setattr(control_loop.metadata, "version", missing)
    calls = compiler(monkeypatch, "")
    assert "Numba is not installed" in control_loop.compile_once(threading.Event()) and calls == [] and not control_loop.ready()


def test_a_start_waits_for_the_compilation_within_its_limit(installed, monkeypatch):
    compiler(monkeypatch, "import time; time.sleep(1)")
    thread = threading.Thread(target=control_loop.compile_once, args=(threading.Event(),))
    thread.start()
    while not control_loop._busy.locked():
        time.sleep(0.001)
    control_loop.wait(0.05)
    with pytest.raises(OmoError, match="still being compiled"):
        control_loop.require()
    control_loop.wait(30)
    assert control_loop.ready()
    control_loop.wait(-1)
    thread.join()


def test_closing_the_service_ends_the_compilation(installed, monkeypatch, tmp_path, capsys):
    compiler(monkeypatch, "import time; time.sleep(60)")
    keeper, start = manage.Keeper(None, tmp_path), time.monotonic()
    keeper.prepare()
    keeper.close()
    assert time.monotonic() - start < 20 and not control_loop.ready()
    assert capsys.readouterr().out == "omo: the control loop is not compiled: exit code -9\n"


def test_the_service_prepares_every_deployed_project(monkeypatch, tmp_path):
    keeper, seen, done = manage.Keeper(None, tmp_path), [], threading.Event()
    monkeypatch.setattr(control_loop, "compile_once", lambda cancelled: seen.append("loop") or "")
    monkeypatch.setattr(manage, "converts", lambda: True)
    monkeypatch.setattr(keeper._store, "list", lambda: [
        {"id": name, "current_build_id": build} for name, build in (("a", "1"), ("b", "2"))])

    def accelerate(project, build):
        seen.append((project, build))
        if project == "b":
            done.set()

    monkeypatch.setattr(keeper, "_accelerate", accelerate)
    keeper.prepare()
    keeper._preparation.join()
    assert done.wait(10) and seen == ["loop", ("a", "1"), ("b", "2")]
