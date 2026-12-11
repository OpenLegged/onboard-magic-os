"""The device's management of the control host: the archive a deployment
travels as, what is refused of one, and the keeper — asked over a real
stream, as the page asks it, with a process standing in for the host."""
from __future__ import annotations

import base64
import functools
import hashlib
import io
import json
import os
import shutil
import signal
import socket
import sys
import tarfile
import threading
import time
from pathlib import Path

import pytest

from omo import manage
from omo._errors import OmoError
from omo.bus import COMMAND, STATE
from omo.manage import CHUNK, EVENT, REPLY, REQUEST, Keeper, Refused, pack_archive, unpack_archive
from omo.wire import WireBus

PROJECT = {"project": "omo-arm", "name": "OMO arm", "files": 3}
ARM = [
    ("main.py", b"from botlab import Simulation\n"),
    ("controller.py", b"robot = Robot('assets/robot.xml')\n"),
    ("assets/robot.xml", b"<mujoco/>\n"),
]
SHA = hashlib.sha256(pack_archive(ARM)).hexdigest()


# -- the archive ---------------------------------------------------------------


def test_an_archive_is_ustar_with_nothing_of_its_maker_and_reads_back_as_it_was_written(tmp_path):
    data = pack_archive(ARM)
    # The header of the first file, field by field.
    head = data[:512]
    assert head[:7] == b"main.py" and head[7:100] == b"\0" * 93
    assert head[100:108] == b"0000644\0"
    assert head[108:124] == b"0000000\0" * 2  # no owner
    assert head[124:136] == b"00000000036\0"  # 30 bytes, in octal
    assert head[136:148] == b"00000000000\0"  # no time
    assert head[156:157] == b"0" and head[157:257] == b"\0" * 100
    assert head[257:265] == b"ustar\x0000"
    blanked = head[:148] + b" " * 8 + head[156:]
    assert head[148:156] == f"{sum(blanked):06o}".encode() + b"\0 "
    # Blocks to the end: the files, two empty ones, then the record's own padding.
    blocks = sum(1 + (len(content) + 511) // 512 for _, content in ARM)
    assert len(data) == 10240
    assert data[blocks * 512 :] == b"\0" * (10240 - blocks * 512)
    # The last file's block: its content, then padding to the block's end.
    content = ARM[-1][1]
    last = (blocks - 1) * 512
    assert data[last : last + len(content)] == content
    assert data[last + len(content) : blocks * 512] == b"\0" * (512 - len(content))

    where = tmp_path / "opened"
    where.mkdir()
    assert unpack_archive(data, where) == [path for path, _ in ARM]
    for path, content in ARM:
        written = where / path
        assert written.read_bytes() == content
        assert (written.stat().st_mode & 0o777) == 0o644


def test_the_same_files_make_the_same_archive_and_the_digest_names_them():
    assert hashlib.sha256(pack_archive(ARM)).hexdigest() == SHA
    again = pack_archive(reversed(ARM))
    assert hashlib.sha256(again).hexdigest() != SHA  # the order is part of it
    assert pack_archive(ARM) == pack_archive(list(ARM))


def test_a_name_past_the_header_is_split_as_ustar_carries_it():
    long = "a" * 70 + "/" + "b" * 40 + "/" + "c.bin"
    data = pack_archive([(long, b"x")])
    head = data[:512]
    assert head[:46] == b"b" * 40 + b"/c.bin"
    assert head[345 : 345 + 70] == b"a" * 70
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        assert archive.getnames() == [long]
    # Nothing splits a last step too long for the name field.
    with pytest.raises(Refused, match="does not fit a tar header"):
        pack_archive([("x/" + "c" * 101, b"x")])


@pytest.mark.parametrize(
    "path",
    ["", "/etc/passwd", "../out.py", "a/../b", "./a", "a//b", "a/./b", "a\\b", "a/\x00b", "x" * 256],
)
def test_a_path_that_is_not_inside_the_project_is_refused_before_it_is_written(path):
    with pytest.raises(Refused):
        pack_archive([(path, b"x")])


def an_archive(*members: tarfile.TarInfo, content=b"x") -> bytes:
    out = io.BytesIO()
    with tarfile.open(fileobj=out, mode="w") as archive:
        for member in members:
            archive.addfile(member, io.BytesIO(content) if member.isfile() else None)
    return out.getvalue()


def a_file(name: str) -> tarfile.TarInfo:
    member = tarfile.TarInfo(name)
    member.size = 1
    return member


def says_more_than_it_holds() -> bytes:
    """An archive whose one header claims 4 KiB of content, cut off inside
    it — a deployment that did not arrive whole."""
    data = bytearray(an_archive(a_file("main.py")))
    data[124:136] = b"00000010000\0"
    blanked = bytes(data[:148]) + b" " * 8 + bytes(data[156:512])
    data[148:156] = f"{sum(blanked):06o}".encode() + b"\0 "
    return bytes(data[: 512 + 600])


def test_what_is_not_a_plain_file_in_the_tree_is_refused_whole(tmp_path):
    link = tarfile.TarInfo("main.py")
    link.type = tarfile.SYMTYPE
    link.linkname = "/etc/passwd"
    hard = tarfile.TarInfo("main.py")
    hard.type = tarfile.LNKTYPE
    hard.linkname = "controller.py"
    folder = tarfile.TarInfo("assets")
    folder.type = tarfile.DIRTYPE
    fifo = tarfile.TarInfo("pipe")
    fifo.type = tarfile.FIFOTYPE
    device = tarfile.TarInfo("dev")
    device.type = tarfile.CHRTYPE
    # A member whose header says more than the archive holds.
    cases = [
        an_archive(link),
        an_archive(hard),
        an_archive(folder),
        an_archive(fifo),
        an_archive(device),
        an_archive(a_file("ok.txt"), a_file("/etc/passwd")),
        an_archive(a_file("ok.txt"), a_file("../out")),
        an_archive(a_file("main.py"), a_file("main.py")),
        says_more_than_it_holds(),
        b"not an archive at all",
    ]
    for data in cases:
        where = tmp_path / "try"
        where.mkdir()
        with pytest.raises(Refused):
            unpack_archive(data, where)
        # Nothing of it is outside the folder it was given — and what was
        # written before the refusal is that folder's own to throw away,
        # which is why the store unpacks into a staging folder.
        assert sorted(path.name for path in tmp_path.iterdir()) == ["try"]
        assert all(path.is_file() for path in where.rglob("*"))
        shutil.rmtree(where)


def test_more_files_than_a_project_may_hold_are_refused(tmp_path, monkeypatch):
    monkeypatch.setattr(manage, "MAX_FILES", 2)
    with pytest.raises(Refused, match="more than 2 files"):
        unpack_archive(pack_archive(ARM), tmp_path)


# -- asked over a stream -------------------------------------------------------


def a_host(script: str):
    """What the keeper is to run, in place of ``omo ros host``: a Python
    process that says what the host says."""
    def command(folder: Path, seconds: float, timeout: float) -> list[str]:
        return [sys.executable, "-u", "-c", script, str(seconds), str(timeout)]
    return command


SAYS_IT_ALL = """
import sys, time
seconds = float(sys.argv[1])
print('OMO arm: 2 joints (joint0, joint1), control 50 Hz, physics 200 Hz')
print('adapter: state on /omo/state, commands on /omo/command')
time.sleep(seconds)
print(f'ran {seconds:g} s: {int(seconds * 50)} control steps, 5 commands accepted, 0 refused')
print('host: standby')
print('joints: joint0=+0.000000')
"""
FAULTS = "import sys, time; time.sleep(float(sys.argv[1])); print('host: fault — command 3 was refused: expired'); sys.exit(1)"
CANNOT_OPEN = "print('omo: error: the model has joints the state does not carry'); sys.exit(1)"
CRASHES = "import os; os._exit(3)"
IGNORES_THE_INTERRUPT = "import signal, sys, time; signal.signal(signal.SIGINT, signal.SIG_IGN); time.sleep(float(sys.argv[1]))"
IGNORES_EVERYTHING = (
    "import signal, sys, time; signal.signal(signal.SIGINT, signal.SIG_IGN); "
    "signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(float(sys.argv[1]))"
)


def soon(done, seconds: float = 10.0) -> None:
    limit = time.monotonic() + seconds
    while not done():
        assert time.monotonic() < limit, "it never happened"
        time.sleep(0.01)


def deploy_as_the_page(ask, arm=ARM, project: dict | None = None, chunk: int = CHUNK) -> dict:
    """A deployment as the page makes it, over ``ask``: announced by its
    digest, sent in chunks, closed — and what the device says it has."""
    said = project or PROJECT
    data = pack_archive(arm)
    digest = hashlib.sha256(data).hexdigest()
    begun = ask(
        "deploy.begin", project=said["project"], name=said["name"], sha256=digest,
        bytes=len(data), files=said["files"],
    )
    assert begun["ok"] and not begun["have"], begun
    for offset in range(0, len(data), chunk):
        answered = ask("deploy.chunk", data=base64.b64encode(data[offset : offset + chunk]).decode())
        assert answered["received"] == min(offset + chunk, len(data))
    ended = ask("deploy.end")
    assert ended["ok"], ended
    return ended["project"]


class Managed:
    """A keeper on a stream and a page at the other end of it, each spun as
    it runs for real. The page can be closed and opened again: the keeper
    takes the next one, as a device does after a reconnect."""

    def __init__(self, root: Path, **options) -> None:
        self.bus = WireBus()
        self.bus.listen("127.0.0.1", 0)
        options.setdefault("grace", 3.0)
        self.keeper = Keeper(self.bus, root, ros="humble", **options)
        self.keeper.start()
        threading.Thread(target=self.bus.spin_forever, daemon=True).start()
        self.page: WireBus | None = None
        self.replies: list[dict] = []
        self.notices: list[dict] = []  # what a page was told unasked, links summed
        self.sent: list[dict] = []  # what the service said, whether or not a page was there
        self.bus.subscribe(EVENT, lambda text: self.sent.append(json.loads(text)))
        self._id = 0

    def connect(self) -> None:
        self.page = WireBus()
        self.page.dial("127.0.0.1", self.bus.port)
        self.page.subscribe(REPLY, lambda text: self.replies.append(json.loads(text)))
        self.page.subscribe(EVENT, lambda text: self.notices.append(json.loads(text)))
        self._id = 0

    def disconnect(self) -> None:
        self.page.close()
        self.page = None

    def ask(self, op: str, wait: float = 10.0, **params) -> dict:
        """One request and its reply; the page is spun while it waits."""
        self._id += 1
        self.page.publish(REQUEST, json.dumps({"id": self._id, "op": op, **params}))
        limit = time.monotonic() + wait
        while not any(reply.get("id") == self._id for reply in self.replies):
            assert self.page.gone is None, f"the link dropped: {self.page.gone}"
            assert time.monotonic() < limit, f"no reply to {op}"
            self.page.spin(0.05)
        replies = [reply for reply in self.replies if reply.get("id") == self._id]
        self.replies[:] = [reply for reply in self.replies if reply.get("id") != self._id]
        return replies[0]

    def hear(self, event: str, seconds: float = 10.0) -> dict:
        """The next notice of a kind, waited for while the page is spun."""
        limit = time.monotonic() + seconds
        while not any(notice.get("event") == event for notice in self.notices):
            assert self.page.gone is None, f"the link dropped: {self.page.gone}"
            assert time.monotonic() < limit, f"no notice {event}"
            self.page.spin(0.05)
        found = [notice for notice in self.notices if notice.get("event") == event]
        self.notices.remove(found[0])
        return found[0]

    def deploy(self, arm=ARM, project: dict | None = None, chunk: int = CHUNK) -> dict:
        return deploy_as_the_page(self.ask, arm, project, chunk)

    def close(self) -> None:
        if self.page is not None:
            self.disconnect()
        self.keeper.close()
        self.bus.close()


@pytest.fixture
def managed(tmp_path, monkeypatch):
    # A stop does not wait the seconds a real host is given: these are stand-ins.
    monkeypatch.setattr(manage, "INTERRUPT_S", 1.0)
    monkeypatch.setattr(manage, "TERMINATE_S", 0.5)
    monkeypatch.setattr(manage, "KILL_S", 0.5)
    held = Managed(tmp_path / "serve", command=a_host(SAYS_IT_ALL))
    held.connect()
    yield held
    held.close()


def test_status_says_what_the_device_is_and_that_nothing_is_deployed(managed):
    reply = managed.ask("status")
    assert reply["ok"]
    assert reply["service"] == "omo" and reply["ros"] == "humble"
    assert reply["version"] == "0.4.1" and reply["python"] == ".".join(map(str, sys.version_info[:3]))
    assert (reply["projects"], reply["run"], reply["chunk"]) == ([], None, CHUNK)
    assert reply["root"].endswith("serve")


def test_a_project_is_deployed_in_chunks_known_by_its_digest_and_only_once(managed):
    record = managed.deploy(chunk=700)
    assert record == {
        "project": "omo-arm", "name": "OMO arm", "sha256": SHA, "bytes": 10240,
        "files": 3, "deployed_at": record["deployed_at"],
    }
    folder = Path(managed.ask("status")["root"]) / "projects" / "omo-arm" / SHA
    assert sorted(str(path.relative_to(folder)) for path in folder.rglob("*") if path.is_file()) == [
        "assets/robot.xml", "controller.py", "main.py",
    ]
    assert [record["sha256"][:12] for record in managed.ask("status")["projects"]] == [SHA[:12]]

    # The same archive again: the device has it, and takes nothing.
    again = managed.ask(
        "deploy.begin", project="omo-arm", name="OMO arm", sha256=SHA, bytes=10240, files=3
    )
    assert again == {"id": again["id"], "ok": True, "have": True, "project": record}


def test_a_deployment_that_is_not_whole_as_announced_is_refused_and_leaves_nothing(managed, tmp_path):
    def begun(**changes) -> dict:
        said = {
            "project": "omo-arm", "name": "OMO arm", "sha256": SHA, "bytes": 10240, "files": 3, **changes,
        }
        reply = managed.ask("deploy.begin", **said)
        assert reply["ok"] and not reply["have"], reply
        return reply

    # More than was announced: refused, and what had arrived is dropped.
    begun()
    refused = managed.ask("deploy.chunk", data=base64.b64encode(b"x" * 10241).decode())
    assert refused["ok"] is False and "more bytes than were announced" in refused["error"]

    incoming = Path(managed.ask("status")["root"]) / "incoming"
    assert list(incoming.iterdir()) == []

    # Not what was announced, byte for byte.
    other = managed.ask(
        "deploy.begin", project="omo-arm", name="OMO arm",
        sha256="0" * 64, bytes=4, files=1,
    )
    assert other["ok"]
    data = pack_archive(ARM)[:4]
    managed.ask("deploy.chunk", data=base64.b64encode(data).decode())
    refused = managed.ask("deploy.end")
    assert refused["ok"] is False and "does not hash" in refused["error"]
    assert list(incoming.iterdir()) == []
    # Nothing half a deployment is left where one is kept.
    projects = incoming.parent / "projects"
    assert projects.is_dir() and list(projects.iterdir()) == []

    # Short of what was announced.
    begun()
    managed.ask("deploy.chunk", data=base64.b64encode(b"x" * 10).decode())
    refused = managed.ask("deploy.end")
    assert refused["ok"] is False and "bytes short" in refused["error"]

    # No deployment announced at all.
    refused = managed.ask("deploy.chunk", data="eHg=")
    assert refused == {"id": refused["id"], "ok": False, "error": "no deployment was announced"}
    assert managed.ask("status")["projects"] == []

    # Announced anew while one was on its way: that one is let go, not mixed in.
    begun()
    managed.ask("deploy.chunk", data=base64.b64encode(b"x" * 10).decode())
    other = managed.ask(
        "deploy.begin", project="omo-arm", name="OMO arm", sha256="1" * 64, bytes=10, files=1
    )
    assert other["ok"] and other["chunk"] == CHUNK
    assert [path.name for path in incoming.iterdir()] == ["1" * 64 + ".part"]
    managed.ask("deploy.chunk", data=base64.b64encode(b"y" * 10).decode())
    refused = managed.ask("deploy.end")
    assert refused["ok"] is False and "does not hash" in refused["error"]

    # What does not name a project.
    for said, why in [
        ({"project": "../out"}, "project must be"),
        ({"project": "omo-arm", "sha256": "zz"}, "sha256 must be"),
        ({"project": "omo-arm", "sha256": SHA, "bytes": 0}, "bytes must be"),
        ({"project": "omo-arm", "sha256": SHA, "name": ""}, "name must be"),
    ]:
        full = {"project": "omo-arm", "name": "OMO arm", "sha256": SHA, "bytes": 10240, "files": 3, **said}
        refused = managed.ask("deploy.begin", **full)
        assert refused["ok"] is False and why in refused["error"], said


def test_a_run_is_started_on_what_is_deployed_and_its_end_is_told(managed):
    managed.deploy()
    refused = managed.ask("start", project="nothing-here", seconds=1)
    assert refused["ok"] is False and "nothing is deployed as nothing-here" in refused["error"]

    reply = managed.ask("start", project="omo-arm", seconds=0.3, timeout=2.0)
    run = reply["run"]
    assert reply["ok"] and run["state"] == "running" and run["id"] == 1
    assert (run["project"], run["sha256"], run["seconds"], run["name"]) == ("omo-arm", SHA, 0.3, "OMO arm")
    assert run["started_at"] <= time.time() and run["pid"] > 0
    assert managed.ask("status")["run"]["state"] == "running"

    # Only one at a time.
    refused = managed.ask("start", project="omo-arm", seconds=1)
    assert refused["ok"] is False and "a run is going (run 1)" in refused["error"]

    # What it printed is read from a line on.
    soon(lambda: len(managed.ask("log")["lines"]) >= 2)
    log = managed.ask("log", after=1, max=1)
    assert log["run"] == 1 and log["lines"][0][0] == 1
    assert log["lines"][0][1].startswith("adapter: ")

    told = managed.hear("run.ended")
    ended = told["run"]
    assert ended["state"] == "ended" and ended["ended"] == "finished" and ended["by"] is None
    assert ended["exit_code"] == 0 and ended["signal"] is None
    assert ended["reason"] == "standby" and 0.3 <= ended["wall"] < 3
    assert [line[1].split(":")[0] for line in ended["lines"]] == [
        "OMO arm", "adapter", "ran 0.3 s", "host", "joints",
    ]
    assert managed.ask("status")["run"] == ended

    # On disk, as the page that comes back reads it.
    root = Path(managed.ask("status")["root"])
    assert json.loads((root / "runs" / "1.json").read_text(encoding="utf-8")) == ended
    assert (root / "runs" / "1.log").read_text(encoding="utf-8").count("\n") == 5


def test_a_run_that_faults_or_cannot_open_is_failed_with_its_own_words(tmp_path, monkeypatch):
    monkeypatch.setattr(manage, "INTERRUPT_S", 1.0)
    for case, (script, reason, code) in enumerate([
        (FAULTS, "fault — command 3 was refused: expired", 1),
        (CANNOT_OPEN, "error: the model has joints the state does not carry", 1),
        (CRASHES, "exit code 3", 3),
    ]):
        held = Managed(tmp_path / str(case), command=a_host(script), grace=5.0)
        held.connect()
        held.deploy()
        held.ask("start", project="omo-arm", seconds=0.1)
        ended = held.hear("run.ended")["run"]
        assert (ended["ended"], ended["exit_code"], ended["reason"]) == (
            "crashed" if code == 3 else "failed", code, reason,
        ), script
        held.close()


def test_the_page_stops_a_run_with_an_interrupt_and_a_stubborn_one_is_made_to(tmp_path, monkeypatch):
    monkeypatch.setattr(manage, "INTERRUPT_S", 1.0)
    monkeypatch.setattr(manage, "TERMINATE_S", 0.5)
    for case, (script, how) in enumerate([
        ("import time; time.sleep(30)", "stopped"),
        (IGNORES_THE_INTERRUPT, "killed"),
        (IGNORES_EVERYTHING, "killed"),
    ]):
        held = Managed(tmp_path / how / str(case), command=a_host(script))
        held.connect()
        held.deploy()
        run = held.ask("start", project="omo-arm", seconds=30)["run"]
        assert run["state"] == "running"
        time.sleep(0.3)
        answered = held.ask("stop", wait=20)
        ended = answered["run"]
        assert answered["ok"] and ended["id"] == run["id"]
        assert (ended["ended"], ended["by"]) == (how, "page"), script
        assert ended["state"] == "ended" and ended["signal"] in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL)
        assert not held.keeper.running
        # Asked again: nothing is going, and the same run is what is said.
        assert held.ask("stop")["run"] == ended
        assert held.hear("run.ended")["run"] == ended
        held.close()


def guarded(command):
    """The keeper's command as its own goes out: started through the guard."""
    def started(folder: Path, seconds: float, timeout: float) -> list[str]:
        return [sys.executable, "-c", manage._ORPHAN_GUARD, *command(folder, seconds, timeout)]

    return started


def test_the_host_takes_the_interrupt_the_service_was_started_without(tmp_path):
    # Started in the background by a shell without job control, a service inherits
    # SIGINT ignored — and a host it started would too: the page's stop would
    # wait its whole time on an interrupt nobody takes, and end it as one made to.
    held = Managed(tmp_path / "ignored", command=guarded(a_host("import sys, time; time.sleep(float(sys.argv[1]))")))
    held.connect()
    held.deploy()
    was = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        run = held.ask("start", project="omo-arm", seconds=30)["run"]
    finally:
        signal.signal(signal.SIGINT, was)
    assert run["state"] == "running"
    time.sleep(0.3)
    ended = held.ask("stop", wait=20)["run"]
    assert (ended["id"], ended["ended"], ended["by"], ended["signal"]) == (run["id"], "stopped", "page", signal.SIGINT)
    assert held.hear("run.ended")["run"] == ended
    held.close()


def test_the_hosts_command_is_omo_ros_host_through_the_guard(tmp_path):
    command = manage.host_command(tmp_path, 1.5, 5.0)
    assert command == [
        sys.executable, "-u", "-c", manage._ORPHAN_GUARD,
        sys.executable, "-u", "-m", "omo", "ros", "host", str(tmp_path),
        "--seconds", "1.5", "--timeout", "5.0", "--namespace", "/omo",
    ]


def test_a_run_past_its_time_and_the_grace_is_made_to_end(tmp_path):
    held = Managed(tmp_path / "late", command=a_host("import time; time.sleep(60)"), grace=0.5)
    held.connect()
    held.deploy()
    held.ask("start", project="omo-arm", seconds=0.2)
    ended = held.hear("run.ended")["run"]
    assert (ended["ended"], ended["by"], ended["wall"] < 4) == ("killed", "watchdog", True)
    assert ended["reason"] == "ended by signal 15"
    held.close()


def test_a_run_outlives_the_link_and_the_page_that_comes_back_reads_how_it_ended(tmp_path):
    held = Managed(tmp_path / "back", command=a_host(SAYS_IT_ALL), grace=5.0)
    held.connect()
    held.deploy()
    run = held.ask("start", project="omo-arm", seconds=0.4)["run"]
    held.disconnect()  # the link dropped under the run
    soon(lambda: held.sent)  # the run ended, and its end was said — to nobody

    held.connect()
    status = held.ask("status")
    assert status["run"]["id"] == run["id"]
    assert status["run"]["ended"] == "finished" and status["run"]["lines"][-1][1] == "joints: joint0=+0.000000"
    assert held.notices == []  # nothing of the run is told again to a page that was not there
    log = held.ask("log")
    assert log["printed"] == 5 and len(log["lines"]) == 5
    assert held.ask("log", after=4)["lines"] == [[4, "joints: joint0=+0.000000"]]
    assert held.ask("log", after=4, max=1)["lines"][-1][0] == 4
    # A stop for a run that is long over says so, and starts nothing.
    assert held.ask("stop")["run"]["ended"] == "finished"
    assert held.ask("deploy.begin", project="omo-arm", name="OMO arm", sha256=SHA, bytes=10240, files=3)["have"]
    held.close()

    # The service restarted: what it had is still there, and the last run is on record.
    again = Managed(tmp_path / "back", command=a_host(SAYS_IT_ALL))
    again.connect()
    assert [record["sha256"] for record in again.ask("status")["projects"]] == [SHA]
    assert again.ask("status")["run"]["ended"] == "finished"
    assert again.ask("start", project="omo-arm", seconds=0.2)["run"]["id"] == 2
    again.hear("run.ended")
    again.close()


def test_a_run_a_former_service_left_going_is_lost_not_running(tmp_path):
    runs = tmp_path / "serve" / "runs"
    runs.mkdir(parents=True)
    (runs / "7.json").write_text(json.dumps({"id": 7, "state": "running", "seconds": 2}), encoding="utf-8")
    held = Managed(tmp_path / "serve", command=a_host(SAYS_IT_ALL))
    held.connect()
    run = held.ask("status")["run"]
    assert (run["state"], run["ended"]) == ("ended", "lost")
    assert "restarted" in run["reason"]
    assert held.ask("deploy.begin", project="omo-arm", name="OMO arm", sha256=SHA, bytes=10240, files=3)["have"] is False
    assert held.ask("start", project="omo-arm", seconds=1)["ok"] is False  # nothing deployed
    held.close()


def test_what_is_not_a_request_is_dropped_and_what_has_no_answer_is_refused(managed):
    managed.page.publish(REQUEST, "not json")
    managed.page.publish(REQUEST, json.dumps({"op": "status"}))
    managed.page.publish(REQUEST, json.dumps({"id": True, "op": "status"}))
    managed.page.publish(REQUEST, json.dumps(["status"]))
    managed.page.publish(REQUEST, json.dumps({"id": "one", "op": "status"}))
    managed.page.spin(0.2)
    assert managed.replies == []

    refused = managed.ask("fly")
    assert refused == {"id": refused["id"], "ok": False, "error": "no such request: fly"}
    for said, why in [
        ({"project": "omo-arm", "seconds": 0}, "seconds must be"),
        ({"project": "omo-arm", "seconds": 1, "timeout": 0}, "timeout must be"),
        ({"project": "omo-arm", "seconds": 1, "sha256": "abc"}, "sha256 must be"),
        ({"seconds": 1}, "project must be"),
        ({"project": "omo-arm", "seconds": 1, "sha256": "0" * 64}, "nothing is deployed as omo-arm at 000000000000"),
    ]:
        refused = managed.ask("start", **said)
        assert refused["ok"] is False and refused["error"].startswith(why), said

    # A deployment of another digest than the one asked for is not taken for it.
    managed.deploy()
    refused = managed.ask("start", project="omo-arm", seconds=1, sha256="0" * 64)
    assert refused["ok"] is False and "nothing is deployed" in refused["error"]
    assert managed.ask("start", project="omo-arm", seconds=0.1)["run"]["sha256"] == SHA
    managed.hear("run.ended")


def test_a_frame_on_the_request_topic_reaches_the_keeper_and_the_bus_carries_the_rest(tmp_path):
    """The keeper is one more subscriber on the stream's bus: the adapter's
    own frames pass it by, unanswered."""
    held = Managed(tmp_path / "aside", command=a_host(SAYS_IT_ALL))
    held.connect()
    states: list[str] = []
    held.bus.subscribe(STATE, states.append)
    held.page.publish(STATE, '{"sequence": 4}')
    soon(lambda: states)
    assert states == ['{"sequence": 4}']
    assert held.replies == []
    held.close()


def test_closing_the_service_ends_a_run_that_is_going(tmp_path):
    held = Managed(tmp_path / "closed", command=a_host("import time; time.sleep(30)"))
    held.connect()
    held.deploy()
    held.ask("start", project="omo-arm", seconds=30)
    time.sleep(0.2)
    assert held.keeper.running
    held.keeper.close()
    assert not held.keeper.running
    record = json.loads((tmp_path / "closed" / "runs" / "1.json").read_text(encoding="utf-8"))
    assert (record["state"], record["ended"], record["by"]) == ("ended", "stopped", "service")
    held.bus.close()


def test_refused_is_an_omo_error():
    assert issubclass(Refused, OmoError)


def test_the_service_carries_the_graph_to_the_stream_and_is_managed_on_it(tmp_path, monkeypatch):
    """``omo ros serve`` whole, on the stand-in for the middleware: the
    graph's frames cross to the page and the page's back, management is
    answered on the same stream, and the service's end ends what it runs."""
    from omo.ros import serve
    from omo.ros.bus import RosBus
    from tests.omo.test_ros import Graph, stand_in

    make = stand_in(monkeypatch)
    made: list = []
    wires: list[WireBus] = []
    runner = {"of": a_host(SAYS_IT_ALL)}

    class Node(make):
        def __init__(self, *args):
            super().__init__(*args)
            made.append(self)

    class Stream(WireBus):
        def __init__(self):
            super().__init__()
            wires.append(self)

    monkeypatch.setattr(sys.modules["rclpy.node"], "Node", Node)
    monkeypatch.setattr(serve, "WireBus", Stream)
    monkeypatch.setattr(
        serve,
        "Keeper",
        functools.partial(Keeper, command=lambda folder, seconds, timeout: runner["of"](folder, seconds, timeout)),
    )
    monkeypatch.setattr(manage, "INTERRUPT_S", 0.5)
    with socket.socket() as spare:
        spare.bind(("127.0.0.1", 0))
        port = spare.getsockname()[1]
    root = tmp_path / "serve"
    ended: dict = {}

    def service():
        try:
            ended["code"] = serve.run(("127.0.0.1", port), root, timeout=2.0)
        except BaseException as error:  # told to the test, not lost with the thread
            ended["error"] = error

    thread = threading.Thread(target=service, daemon=True)
    thread.start()

    page = WireBus()  # the adapter's end of the stream: where the page is
    commands: list[str] = []
    replies: list[dict] = []
    notices: list[dict] = []
    page.subscribe(COMMAND, commands.append)
    page.subscribe(REPLY, lambda text: replies.append(json.loads(text)))
    page.subscribe(EVENT, lambda text: notices.append(json.loads(text)))
    asked = 0

    def until(done) -> None:
        """Wait for ``done`` while the page is spun, so that it can arrive."""
        limit = time.monotonic() + 10
        while not done():
            assert time.monotonic() < limit, "it never happened"
            page.spin(0.05)

    def ask(op: str, **params) -> dict:
        nonlocal asked
        asked += 1
        page.publish(REQUEST, json.dumps({"id": asked, "op": op, **params}))
        until(lambda: [reply for reply in replies if reply.get("id") == asked])
        return [reply for reply in replies if reply.get("id") == asked][0]

    try:
        for _ in range(200):
            try:
                page.dial("127.0.0.1", port)
                break
            except OmoError:
                time.sleep(0.05)
        soon(lambda: made and page.connected)

        # The control host's end on the graph, as ``omo ros host`` is: it
        # takes the adapter's state and sends commands back.
        control = make()
        Graph(made[0], control)
        side = RosBus(control, publish=("command",))
        states: list[str] = []
        side.subscribe("state", states.append)
        # Sent again until both have crossed: the relay subscribes as the
        # service comes up, and what came before that is nobody's.
        for _ in range(100):
            page.publish(STATE, '{"sequence": 7}')
            side.publish("command", '{"frame": 1}')
            page.spin(0.02)
            side.spin(0.02)
            if states and commands:
                break
        assert states[0] == '{"sequence": 7}' and commands[0] == '{"frame": 1}'

        # Management, on the same stream.
        status = ask("status")
        assert status["ok"] and status["service"] == "omo" and status["root"] == str(root)
        assert (status["ros"], status["projects"], status["run"]) == (os.environ.get("ROS_DISTRO"), [], None)
        record = deploy_as_the_page(ask)
        assert record["sha256"] == SHA
        assert [found["project"] for found in ask("status")["projects"]] == ["omo-arm"]

        # A run on it, its end told on the same stream.
        run = ask("start", project="omo-arm", seconds=0.3)["run"]
        assert run["state"] == "running"
        until(lambda: notices)
        assert notices[0]["event"] == "run.ended"
        assert (notices[0]["run"]["id"], notices[0]["run"]["ended"]) == (run["id"], "finished")

        # What is going when the service ends does not outlive it.
        runner["of"] = a_host("import time; time.sleep(30)")
        run = ask("start", project="omo-arm", seconds=30)["run"]
        assert run["state"] == "running"
    finally:
        if wires:
            wires[0].close()  # the stream's end: the service's own follows
        thread.join(15)
        page.close()
    assert ended == {"code": 0}
    assert made[0].destroyed
    record = json.loads((root / "runs" / "2.json").read_text(encoding="utf-8"))
    assert (record["state"], record["ended"], record["by"]) == ("ended", "stopped", "service")
