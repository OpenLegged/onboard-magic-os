"""The board service owns its host and any in-progress controller handoff."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

from omo.ros import serve
from scripts import board_services as board


@pytest.mark.skipif(os.name != "posix", reason="systemd uses POSIX signals")
def test_term_drains_the_keeper_and_restores_the_callers_handler(tmp_path):
    # Deliver real signals in an isolated interpreter. No systemd, gateway
    # socket, ROS nodes or device commands are needed.
    code = """
import signal
import sys
from pathlib import Path
from omo.ros import serve

events = []
class RecordingKeeper(serve.Keeper):
    def close(self):
        events.append('closing')
        signal.raise_signal(signal.SIGTERM)
        super().close()
        events.append('closed')

def terminate():
    signal.raise_signal(signal.SIGTERM)
    raise AssertionError('TERM did not interrupt the service')

serve.Keeper = RecordingKeeper
wire = serve.WireBus()
wire.spin_forever = terminate
previous = signal.getsignal(signal.SIGTERM)
result = serve._run_service(None, wire, Path(sys.argv[1]), namespace='/omo',
                            timeout=5, inspection=None, device=None, port=0)
assert result == 0 and events == ['closing', 'closed']
assert signal.getsignal(signal.SIGTERM) == previous
"""
    env = dict(os.environ, HOME=str(tmp_path), PYTHONPATH=str(Path(serve.__file__).resolve().parents[2]))
    subprocess.run([sys.executable, "-B", "-c", code, str(tmp_path)], env=env, check=True, timeout=10)


def test_stop_signals_only_the_keeper_first_and_old_unit_can_upgrade(tmp_path, monkeypatch):
    files = board.unit_files(tmp_path, tmp_path / "release", "board")
    marker, _, body = files[board.CONTROLLER].partition("\n")
    assert marker == f"# OMO {board.digest(str(tmp_path))} {board.digest(body)}"
    assert "KillMode=mixed\n" in body and "TimeoutStopSec=3min\n" in body

    old = body.replace("KillMode=mixed\nTimeoutStopSec=3min\n", "")
    service = tmp_path / board.CONTROLLER
    service.write_text(f"# OMO {board.digest(str(tmp_path))} {board.digest(old)}\n{old}")
    (tmp_path / board.TARGET).write_text(files[board.TARGET])
    env = tmp_path / "board.env"
    env.touch()
    monkeypatch.setattr(board, "status", lambda name: {
        "LoadState": "loaded" if name in files else "not-found", "ActiveState": "inactive",
    })
    changed, states, retired = board.inspect_units(tmp_path, files, env)
    assert changed and not retired and states[board.CONTROLLER] == "inactive"
    service.write_text(files[board.CONTROLLER])
    assert not board.inspect_units(tmp_path, files, env)[0]
