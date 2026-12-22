"""Controller placement is scoped to one project and one control process."""

import os
import sys

import pytest

from omo import _cli, affinity, manage
from omo.real.worker import open_policy
from tests.omo.test_manage import Managed, a_host
from tests.omo.test_manage_ownership import deploy
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig


def test_clusters_are_captured_before_the_service_narrows_its_mask(monkeypatch):
    allowed = {2, 4, 6, 9}
    capacities = {2: 440, 4: 450, 6: 1000, 9: 1024}

    def bind(pid, cpus):
        assert pid == 0
        allowed.clear()
        allowed.update(cpus)

    monkeypatch.setattr(affinity.sys, "platform", "linux")
    monkeypatch.setattr(affinity.os, "sched_getaffinity", lambda pid: allowed.copy(), raising=False)
    monkeypatch.setattr(affinity.os, "sched_setaffinity", bind, raising=False)
    monkeypatch.setattr(affinity.Path, "read_text", lambda path: str(capacities[int(path.parent.name[3:])]))
    with affinity.hil_cpus() as clusters:
        assert allowed == {2, 4}
        assert affinity.controller_cpus("big", clusters)[0] == [6, 9]
        assert affinity.controller_cpus("little", clusters)[0] == [2, 4]
        assert affinity.controller_cpus("auto", clusters) == ([], None)
        assert allowed == {2, 4}
    assert allowed == set(capacities)


def test_hil_selects_again_for_each_project(tmp_path, monkeypatch):
    launches = []

    def capture(command, cpus):
        launches.append(cpus)
        return command

    monkeypatch.setattr(manage, "controller_command", capture)
    page = Managed(tmp_path, command=a_host("pass"), cpu_clusters={"little": {1}, "big": {3, 5}})
    page.connect()
    try:
        for preference in ("big", "little", "auto", None):
            doc = {"inference": {"cpu_affinity": preference}} if preference else {}
            start = page.ask("start", **deploy(page, doc))
            assert start["ok"], start
            run = page.hear("run.ended")["run"]
            assert run["ended"] == "finished"
            notes = [line for _, line in run["lines"] if line.startswith("omo-affinity:")]
            if launches[-1]:
                assert len(notes) == 1 and str(launches[-1]) in notes[0]
            else:
                assert not notes
        assert launches == [[3, 5], [1], [], []]
    finally:
        page.close()


def test_unknown_topology_explicitly_inherits_and_auto_is_silent(monkeypatch):
    monkeypatch.setattr(affinity, "cpu_clusters", lambda: pytest.fail("re-probed the service mask"))
    assert affinity.controller_cpus("auto", {}) == ([], None)
    command = ["host"]
    cpus, note = affinity.controller_cpus("big", {})
    assert affinity.controller_command(command, cpus) is command
    assert "inheriting affinity" in note


def test_standalone_host_restores_affinity_after_an_error(tmp_path, monkeypatch):
    config = tmp_path / "config"
    config.mkdir()
    (config / "sim2real.yaml").write_text("inference: {cpu_affinity: big}")
    changes = []
    monkeypatch.setattr(affinity, "cpu_clusters", lambda: {"big": {3, 4}, "little": {1, 2}})
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: {1, 2, 3, 4}, raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", lambda pid, cpus: changes.append(set(cpus)), raising=False)

    def host(args):
        assert changes == [{3, 4}]
        raise RuntimeError("disconnected")

    monkeypatch.setattr(_cli, "_cmd_wire_host", host)
    with pytest.raises(RuntimeError, match="disconnected"):
        _cli.main(["wire", "host", str(tmp_path), "--seconds", "1", "--to", "127.0.0.1:12345"])
    assert changes == [{3, 4}, {1, 2, 3, 4}]


@pytest.mark.skipif(sys.platform != "linux", reason="Linux scheduling API")
def test_compute_child_inherits_fds_but_sender_keeps_its_mask(project, rig):
    from botlab._runtime import _tape

    # Like the service, compile before starting the single-core worker so
    # compilation time cannot consume the policy handshake timeout.
    assert _tape.compile_kernels()
    allowed = os.sched_getaffinity(0)
    target = {min(allowed)}
    with open_policy(project, lambda: True, rig.guard, sorted(target)) as policy:
        assert os.sched_getaffinity(policy.process.pid) == target
        assert os.sched_getaffinity(0) == allowed
