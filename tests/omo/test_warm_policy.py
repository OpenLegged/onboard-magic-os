"""The real sender can use a prepared worker without sharing run state or a robot."""
import os
import socket
import threading
from contextlib import closing, contextmanager
from dataclasses import replace
from unittest.mock import Mock

import pytest
from botlab._control_plan import export_control_plan
from botlab._project import load_project
from botlab.hil import protocol

from omo import _clock as time
from omo import manage, standby
from omo._errors import AuthorityError
from omo.adapter.manifest import ProjectSettings
from omo.botlab_project import CompiledProject
from omo.real.keyboard import KeyboardSender
from omo.real.worker import PolicyLink, _reports, compute_worker, open_policy
from tests.omo.test_keyboard_worker import CONTROLLER
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_step_wire import STATE


def _step(link, guard, keys, pressed):
    time.sleep(max(0., link.due - guard.clock()))
    assert keys.send(pressed, guard.clock())
    stamp = STATE.stamp + link.sequence * .02
    state = replace(STATE, stamp=stamp)
    link.request(guard, (state, None, (stamp, stamp), .001), guard.clock())
    deadline = guard.clock() + 2
    while guard.clock() < deadline:
        frame = link.poll(guard)
        assert not link.end, link.end
        if frame is None:
            time.sleep(.001)
            continue
        assert (frame.generation, frame.session) == (guard.generation, guard.session)
        report = link.report(frame.sequence)
        while report is None and guard.clock() < deadline:
            report = link.report(frame.sequence)
        return report["metrics"]["command_vx"]
    pytest.fail("no reply from prepared controller")


@pytest.mark.skipif(not standby.SUPPORTED, reason="needs local descriptor passing")
def test_prepared_policy_starts_with_fresh_session_and_keyboard(project, rig):
    (project / "controller.py").write_text(CONTROLLER.format(phase=""))
    (project / "botlab.identity.json").write_text('{"id":"arm"}')
    (project / "control-plan.json").write_bytes(export_control_plan(load_project(project)))
    guard = rig.guard
    guard.clock = time.monotonic

    key = ("arm", "version")
    env = manage._host_environment(ort_threads=ProjectSettings().ort_threads)

    @contextmanager
    def prepare(selected):
        assert selected == key
        yield project, env, ProjectSettings(), {}, manage._ORPHAN_GUARD, standby.PreparedModels([], None, {})

    with closing(standby.Standby()) as pool:
        pool.select(key, prepare)
        worker = pool.worker
        assert worker.ready.wait(30)
        process = worker.process
        for generation in (1, 2):
            assert pool.take(key, manage._host_environment) is worker and worker.process is process
            guard.generation, guard.session = generation, f"new-{generation}"
            with closing(KeyboardSender()) as keys:
                with worker.policy(keys.reader.fileno()) as fds:
                    # Stand in for the two descriptors inherited by the sender process.
                    inherited = [os.dup(fd) for fd in fds]
                with open_policy(project, lambda: True, guard, warm_policy=inherited) as link:
                    assert link.process is None and link.keyboard
                    assert link.sequence == 0 and not link.waiting and not link.telemetry
                    assert _step(link, guard, keys, []) == 0.
                    assert _step(link, guard, keys, ["KeyW"]) == pytest.approx(.03)
                    assert link.sequence == 2
                assert worker.job.done.wait(3) and worker.job.code == 0
                assert worker.ready.wait(10)
    assert process.poll() is not None


@pytest.mark.parametrize(("alive", "error"), [(False, "cancelled"), (True, "layouts differ")])
def test_warm_handshake_checks_layout_and_cancellation(rig, alive, error):
    control, peer = socket.socketpair()
    reports, output = socket.socketpair()
    with peer, output:
        peer.sendall(b'{"ready":true,"names":[]}\n')
        with pytest.raises(AuthorityError, match=error):
            with open_policy(None, lambda: alive, rig.guard, warm_policy=[control.detach(), reports.detach()]):
                pytest.fail("a failed handshake cannot reach the sender")
        assert output.recv(1) == b""


def test_warm_worker_eof_is_fatal_without_a_process_handle():
    local, remote = socket.socketpair()
    with local, remote:
        local.setblocking(False)
        link = PolicyLink(local, None, None, None, None)
        assert link._read_reply() is None
        remote.close()
        with pytest.raises(AuthorityError, match="disconnected"):
            link._read_reply()


def test_stopping_unblocks_a_stalled_display(monkeypatch):
    started = threading.Event()
    finished = threading.Event()

    def blocked(channel, report):
        started.set()
        channel.recv(1)
        finished.set()

    monkeypatch.setattr(protocol, "send", blocked)
    monkeypatch.setattr(CompiledProject, "step_telemetry", lambda result: {})
    local, peer = socket.socketpair()
    with local, peer:
        with _reports(local) as steps:
            steps.put((1, None, None))
            assert started.wait(1)
        assert finished.is_set()


def test_bad_warm_handshake_disposes_the_opened_project(tmp_path):
    local, peer = socket.socketpair()
    reports, output = socket.socketpair()
    prepared = Mock()
    with local, reports:
        local.sendall(b'{}\n')
        with pytest.raises(TypeError):
            compute_worker(tmp_path, peer.detach(), output.detach(), prepared=prepared)
        assert b'"error"' in local.recv(512)
        assert reports.recv(1) == b""
        prepared.close.assert_called_once_with()
