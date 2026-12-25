"""Controller placement is scoped to one project and one control process."""

import json
import os
import queue
import subprocess
import sys
import threading
from collections import defaultdict, deque
from contextlib import closing, contextmanager
from dataclasses import replace
from itertools import count
from pathlib import Path
from types import SimpleNamespace

import pytest
from botlab.hil.wsstream import WebSocketStream

from omo import _cli, affinity, manage, transport, wire
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE
from omo.contract import CONTROL, STOP, Receipt
from omo.manage import EVENT, REPLY, REQUEST
from omo.real.worker import open_policy
from omo.ros import serve
from tests.omo.conftest import ARM_CONTROLLER, write_arm_project
from tests.omo.gateway_support import DEVICE, TOKEN, browser_socket, session_socket
from tests.omo.test_board_gateway import open_pipe
from tests.omo.test_manage import Managed, a_host, deploy_as_the_page
from tests.omo.test_manage_ownership import deploy
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_web_sim import BROWSER, INITIAL
from tests.omo.test_wire import spin_until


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
        # The default: the big cores, said in the run's log.
        assert affinity.controller_cpus("auto", clusters) == ([6, 9], "omo-affinity: auto requested, big CPUs [6, 9]")
        assert allowed == {2, 4}
    assert allowed == set(capacities)


def test_hil_selects_again_for_each_project(tmp_path, monkeypatch):
    launches = []

    def capture(command, cpus, clusters=None, *, prefer=False):
        launches.append((cpus, prefer))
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
            cpus, prefer = launches[-1]
            assert len(notes) == 1 and str(cpus) in notes[0], (notes, cpus)
            # Only the default's CPUs are a preference, to keep where they are allowed.
            assert ("auto requested" in notes[0]) == prefer
        assert launches == [([3, 5], False), ([1], False), ([3, 5], True), ([3, 5], True)]
    finally:
        page.close()


def test_a_controller_that_chose_no_cpus_loads_on_every_cpu_the_service_may_use(monkeypatch):
    clusters = {"little": {0, 1, 2, 3}, "big": {4, 5, 6, 7}}
    inherited = {0, 1, 2, 3}
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: set(inherited), raising=False)
    command = ["python", "-m", "omo", "wire", "host", "p", "--local-fd", "3", "--page-fd", "4"]

    # No choice: told to load wide and to control on what it inherits — the last arguments, as the
    # service's own are last otherwise.
    assert affinity.controller_command(command, [], clusters) == [
        *command, "--load-cpus", "0,1,2,3,4,5,6,7"]
    # A project's own choice is pinned before it execs, as ever: nothing to go back from.
    pinned = affinity.controller_command(command, [4, 5, 6, 7], clusters)
    assert pinned[:2] == [sys.executable, "-S"] and pinned[-len(command):] == command
    assert "--load-cpus" not in pinned
    # An unknown topology, or a service that never narrowed its mask: the command as it was.
    assert affinity.controller_command(command, [], None) is command
    assert affinity.controller_command(command, [], {}) is command
    inherited.update(clusters["big"])
    assert affinity.controller_command(command, [], clusters) is command
    assert affinity.loading_cpus(None) == [] and affinity.loading_cpus({}) == []


def test_loading_opens_the_mask_and_puts_every_thread_back_before_control(monkeypatch, capsys):
    masks = {11: {0, 1, 2, 3}, 12: {0, 1, 2, 3}, 13: {4, 5, 6, 7}}  # two threads, and one a runtime started wide
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid=0: set(masks[pid if pid else threading.get_ident()]), raising=False)
    monkeypatch.setattr(os, "sched_setaffinity",
                        lambda pid, cpus: masks.__setitem__(pid or threading.get_ident(), set(cpus)), raising=False)
    monkeypatch.setattr(affinity, "Path", lambda path: SimpleNamespace(
        iterdir=lambda: [SimpleNamespace(name=str(tid)) for tid in masks]))
    monkeypatch.setattr(threading, "get_ident", lambda: 11, raising=False)

    loading = affinity.Loading("4,5,6,7")
    assert masks[11] == {4, 5, 6, 7} and masks[12] == {0, 1, 2, 3}
    loading.control_again()
    assert all(mask == {0, 1, 2, 3} for mask in masks.values())
    assert "loaded on CPUs [4, 5, 6, 7], controlling on the inherited CPUs [0, 1, 2, 3]" in capsys.readouterr().err

    # Nothing to go back from: no word of it.
    affinity.Loading("0,1,2,3").control_again()
    assert capsys.readouterr().err == ""


def test_load_cpus_is_the_paired_services_to_give(tmp_path, monkeypatch, capsys):
    given = []
    monkeypatch.setattr(affinity, "Loading", lambda cpus: given.append(cpus) or "loading")
    monkeypatch.setattr("omo.local.run_direct",
                        lambda project, service_fd, page_fd, *, loading, **options: given.append(loading) or 0)
    project = str(tmp_path)
    # A host that dialed an adapter itself was given nothing to go back to.
    assert _cli.main(["wire", "host", project, "--to", "127.0.0.1:12345", "--load-cpus", "4,5,6,7"]) == 1
    assert "--load-cpus is given by the paired service" in capsys.readouterr().err
    assert not given
    paired = ["wire", "host", project, "--local-fd", "3", "--page-fd", "4"]
    assert _cli.main([*paired, "--load-cpus", "4,5,6,7"]) == 0
    assert _cli.main(paired) == 0
    assert given == ["4,5,6,7", "loading", None]


def test_the_services_one_time_project_work_runs_on_every_cpu_it_may_use(tmp_path, monkeypatch):
    places = []

    @contextmanager
    def placement(cpus):
        places.append(set(cpus))
        yield

    monkeypatch.setattr(manage, "placement", placement)
    # This test tracks service work. The synthetic CPU IDs need not exist on the test host.
    monkeypatch.setattr(manage, "controller_command", lambda command, *args, **kwargs: command)
    held = Managed(tmp_path, command=a_host("pass"), cpu_clusters={"little": {1}, "big": {3, 5}})
    held.connect()
    try:
        for _ in range(2):
            assert held.ask("start", **deploy(held, {}))["ok"]
            assert held.hear("run.ended")["run"]["ended"] == "finished"
    finally:
        held.close()
    # Each start prepares the project twice — the archive, then the models — both on every CPU.
    assert places == [{1, 3, 5}] * 4


@pytest.mark.skipif(sys.platform != "linux" or len(os.sched_getaffinity(0)) < 3,
                    reason="a board with a slow and a fast core: three CPUs the service may pin")
def test_a_paired_auto_controller_is_on_the_big_cpus_from_its_first_control(tmp_path, monkeypatch):
    allowed = sorted(os.sched_getaffinity(0))
    clusters = {"little": set(allowed[:2]), "big": {allowed[2]}}
    monkeypatch.setattr(affinity, "cpu_clusters", lambda: clusters)
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    # The controller is a subprocess of this checkout's CLI.
    monkeypatch.setenv("PYTHONPATH", str(Path(serve.__file__).resolve().parents[2]))
    started = queue.Queue()
    create = serve._gateway

    def capture(*args, **kwargs):
        server = create(*args, **kwargs)
        started.put(server)
        return server

    monkeypatch.setattr(serve, "_gateway", capture)
    service = threading.Thread(
        target=serve.run, args=(("127.0.0.1", 0), tmp_path / "store"),
        kwargs={"local": True, "device": DEVICE}, daemon=True,
    )
    service.start()
    server = started.get(timeout=5)
    url = f"ws://127.0.0.1:{server.socket.getsockname()[1]}"
    runs = tmp_path / "store" / "runs"
    try:
        with session_socket(url), browser_socket(url) as ws, closing(wire.WireBus()) as page:
            open_pipe(ws)
            page.attach(WebSocketStream(ws))
            messages = defaultdict(deque)
            for topic in (RESET, COMMAND, REPLY, EVENT):
                page.subscribe(topic, messages[topic].append)
            ids = count(1)

            def take(topic):
                spin_until(page, lambda: messages[topic] or (topic in (RESET, COMMAND) and messages[EVENT]))
                assert messages[topic], messages[EVENT]
                return messages[topic].popleft()

            def answer(number):
                reply = json.loads(take(REPLY))
                assert reply["id"] == number and reply["ok"], reply
                return reply

            def ask(op, **params):
                number = next(ids)
                page.publish(REQUEST, json.dumps(dict(id=number, op=op, **params)))
                return answer(number)

            def reset(generation):
                info = replace(BROWSER, dimensions={"nq": 2, "nv": 2, "nu": 2})
                state = replace(INITIAL, generation=generation, qpos=(0.0, 0.0), qvel=(0.0, 0.0))
                page.publish(INFO, transport.encode_info(info))
                page.publish(STATE, transport.encode_state(state))
                return state

            def acknowledge(state, kind, sequence):
                frame = transport.decode_frame(take(COMMAND))
                assert (frame.generation, frame.kind, frame.sequence) == (state.generation, kind, sequence)
                receipt = Receipt(True, sequence, None, state.stamp, frame.target_id, frame.generation,
                                  frame.session, kind)
                page.publish(RECEIPT, transport.encode_receipt(receipt))
                return frame.session

            folder = write_arm_project(tmp_path / "arm",
                                       controller=ARM_CONTROLLER.replace("target=", "control="), target=(1.5, -2.0))
            project = deploy_as_the_page(
                ask, [(path.name, path.read_bytes()) for path in sorted(folder.iterdir())])
            state = reset(1)
            launch = ask("start", project_id=project["id"], build_id=project["current_build_id"])
            assert launch["ok"], launch
            generation, _ = transport.decode_web_reset(take(RESET))
            state = reset(generation + 1)
            # The first control came from the big CPU the service knows of, as every thread of
            # the controller does: the mask was the controller's before it execed.
            acknowledge(state, CONTROL, 1)
            assert os.sched_getaffinity(launch["run"]["pid"]) == {allowed[2]}
            number = next(ids)
            page.publish(REQUEST, json.dumps({"id": number, "op": "stop"}))
            acknowledge(state, STOP, 1)
            assert answer(number)["run"]["ended"] == "stopped"
    finally:
        server.shutdown()
        service.join(timeout=10)
        assert not service.is_alive()
    log = (runs / "1.log").read_text()
    assert f"omo-affinity: auto requested, big CPUs [{allowed[2]}]" in log
    assert "loaded on" not in log and "not allowed" not in log


@pytest.mark.skipif(sys.platform != "linux", reason="Linux scheduling API")
def test_an_auto_launch_keeps_what_it_inherited_where_its_big_cpus_are_not_allowed():
    inherited = sorted(os.sched_getaffinity(0))
    wanted = max(inherited) + 1000  # no such CPU
    placed = subprocess.run(
        [sys.executable, "-S", "-c", affinity._PREFER, str(wanted),
         sys.executable, "-c", "import os; print('mask', sorted(os.sched_getaffinity(0)))"],
        capture_output=True, text=True, timeout=30)
    assert placed.returncode == 0, placed.stderr
    assert placed.stdout.strip() == f"mask {inherited}"
    assert (f"omo-affinity: auto, on the inherited CPUs {inherited}: "
            f"the big CPUs [{wanted}] are not allowed (") in placed.stderr


def test_an_auto_launch_says_when_a_cpuset_keeps_some_of_its_cpus(monkeypatch, capsys):
    masks = {0: {0, 1, 2, 3}}

    def set_affinity(pid, cpus):
        masks[pid] = set(cpus) & set(range(6))  # the cpuset allows 0-5 only

    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: set(masks[pid]), raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", set_affinity, raising=False)
    monkeypatch.setattr(os, "execvp", lambda *args: None)
    monkeypatch.setattr(sys, "argv", ["-c", "4,5,6,7", "host"])
    exec(affinity._PREFER, {})
    assert masks[0] == {4, 5}
    assert ("omo-affinity: auto, on the allowed CPUs [4, 5], not all of the big CPUs [4, 5, 6, 7]"
            in capsys.readouterr().err)


def test_unknown_topology_explicitly_inherits_and_auto_says_so(monkeypatch):
    # macOS has no Linux affinity APIs. Unknown topology needs neither one.
    monkeypatch.delattr(os, "sched_getaffinity", raising=False)
    monkeypatch.delattr(os, "sched_setaffinity", raising=False)
    monkeypatch.setattr(affinity, "cpu_clusters", lambda: pytest.fail("re-probed the service mask"))
    # Nothing to prefer: the CPUs it inherited, and a line in the log that says so.
    assert affinity.controller_cpus("auto", {}) == (
        [], "omo-affinity: auto requested, no distinct CPU clusters available, inheriting affinity")
    command = ["host"]
    assert affinity.controller_command(command, [], {}, prefer=True) is command
    cpus, note = affinity.controller_cpus("big", {})
    assert affinity.controller_command(command, cpus) is command
    assert "inheriting affinity" in note


def test_only_an_auto_launch_prefers_its_cpus(monkeypatch):
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: {1, 2, 3, 4}, raising=False)
    monkeypatch.setattr(affinity, "cpu_clusters", lambda: {"big": {3, 4}, "little": {1, 2}})
    for preference in ("auto", "big", "little"):
        cpus, note = affinity.controller_cpus(preference)
        expected = [3, 4] if preference != "little" else [1, 2]
        assert cpus == expected
        assert f"omo-affinity: {preference} requested, {'big ' if preference == 'auto' else ''}CPUs {expected}" == note
        pinned = affinity.controller_command(["host"], cpus, prefer=preference == "auto")
        assert pinned[3] == (affinity._PREFER if preference == "auto" else affinity._BIND)
        assert pinned[4] == ",".join(map(str, expected)) and pinned[5:] == ["host"]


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


def test_a_standalone_auto_host_runs_on_the_big_cpus_and_is_quiet_with_none(tmp_path, monkeypatch, capsys):
    config = tmp_path / "config"
    config.mkdir()
    (config / "sim2real.yaml").write_text("inference: {cpu_affinity: auto}")
    changes = []
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: {1, 2, 3, 4}, raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", lambda pid, cpus: changes.append(set(cpus)), raising=False)
    monkeypatch.setattr(_cli, "_cmd_wire_host", lambda args: 0)
    command = ["wire", "host", str(tmp_path), "--seconds", "1", "--to", "127.0.0.1:12345"]

    monkeypatch.setattr(affinity, "cpu_clusters", lambda: {"big": {3, 4}, "little": {1, 2}})
    assert _cli.main(command) == 0
    assert changes == [{3, 4}, {1, 2, 3, 4}]
    assert capsys.readouterr().err == "omo-affinity: auto requested, big CPUs [3, 4]\n"
    # Nothing to prefer: nothing placed, and — on a console, not in a run log — nothing said.
    monkeypatch.setattr(affinity, "cpu_clusters", lambda: {})
    assert _cli.main(command) == 0
    assert changes == [{3, 4}, {1, 2, 3, 4}] and capsys.readouterr().err == ""


def test_a_placement_a_cpuset_narrows_says_the_cpus_it_got(monkeypatch, capsys):
    cpuset = set(range(6))  # 6 and 7 are not allowed, though the topology names them big
    masks = {0: set(cpuset)}

    def narrow(pid, cpus):
        masks[pid] = set(cpus) & cpuset

    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: set(masks[pid]), raising=False)
    monkeypatch.setattr(os, "sched_setaffinity", narrow, raising=False)
    with affinity.placement([4, 5, 6, 7]):
        assert os.sched_getaffinity(0) == {4, 5}
    assert os.sched_getaffinity(0) == cpuset
    assert "omo-affinity: on the allowed CPUs [4, 5], not all of [4, 5, 6, 7]" in capsys.readouterr().err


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


@pytest.mark.skipif(sys.platform != "linux", reason="Linux scheduling API")
def test_a_policy_the_default_placed_elsewhere_than_it_preferred_is_said_to(project, rig, capsys):
    from botlab._runtime import _tape

    assert _tape.compile_kernels()
    allowed = os.sched_getaffinity(0)
    nowhere = [max(allowed) + 1000]  # no such CPU
    # The default's CPUs are a preference: the worker keeps what it inherited, and the sender
    # says where it is — the worker has no stderr of its own.
    with open_policy(project, lambda: True, rig.guard, nowhere, prefer=True) as policy:
        assert os.sched_getaffinity(policy.process.pid) == allowed
        assert os.sched_getaffinity(0) == allowed
    assert (f"omo-affinity: auto, the policy is on CPUs {sorted(allowed)}, not on all of {nowhere}"
            in capsys.readouterr().err)
    # Placed as preferred: nothing to say.
    with open_policy(project, lambda: True, rig.guard, [min(allowed)], prefer=True):
        pass
    assert "omo-affinity" not in capsys.readouterr().err


def test_no_affinity_api_keeps_inherited_placement(monkeypatch):
    monkeypatch.delattr(os, "sched_getaffinity", raising=False)
    with affinity.placement([1, 2]):
        assert affinity.controller_command(["host"], []) == ["host"]
