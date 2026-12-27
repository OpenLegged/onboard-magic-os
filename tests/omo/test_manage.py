"""The device's management of the control host: the archive a deployment
travels as, what is refused of one, and the keeper — asked over a real
stream, as the page asks it, with a process standing in for the host."""
from __future__ import annotations

import base64
import functools
import gzip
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
import zlib
from pathlib import Path

import pytest
from botlab._project import python_release_project_digest
from botlab.hil import artifacts
from botlab.hil.artifacts import build_digest

from omo import manage
from omo._errors import OmoError
from omo.bus import COMMAND, STATE
from omo.hil.store import ControllerStore
from omo.manage import CHUNK, EVENT, REPLY, REQUEST, Keeper, Refused, pack_archive, unpack_archive
from omo.wire import WireBus
from tests.omo.robot_samples import decode_frame

PROJECT = {"id": "omo-arm", "name": "OMO arm"}
ARM = [
    ("main.py", b"from botlab import Simulation\n"),
    ("controller.py", b"robot = Robot('assets/robot.xml')\n"),
    ("assets/robot.xml", b"<mujoco/>\n"),
]
SHA = hashlib.sha256(pack_archive(ARM)).hexdigest()
SECOND = [*ARM, ("extra.py", b"revision = 2\n")]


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


def test_empty_archive_has_no_members_and_writes_nothing(tmp_path):
    assert unpack_archive(pack_archive([]), tmp_path) == []
    assert not list(tmp_path.iterdir())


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
        # which is why the keeper unpacks into a temporary folder.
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
    def command(folder: Path, seconds: float | None, timeout: float) -> list[str]:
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


def controller_manifest(arm=ARM, *, data=None) -> dict:
    data = pack_archive(arm) if data is None else data
    digest = hashlib.sha256(data).hexdigest()
    sources = {path: content.decode() for path, content in arm if path.endswith(".py")}
    manifest = {
        "schema": 1, "project": dict(PROJECT), "execution_kind": "controller", "backend": "omo",
        "project_digest": python_release_project_digest(PROJECT, sources),
        "control_hz": 50, "physics_hz": 200,
        "resources": [{
            "kind": "archive", "id": "project", "path": f"blobs/{digest}",
            "sha256": digest, "size": len(data), "config": {"files": len(arm)},
        }],
    }
    manifest["build_id"] = build_digest(manifest)
    return manifest


def reference(manifest):
    return {"project_id": manifest["project"]["id"], "build_id": manifest["build_id"]}


MANIFEST = controller_manifest()
START = reference(MANIFEST)


def put(ask, staging, data, digest=SHA):
    return ask("blob.put", staging=staging, sha256=digest, data=base64.b64encode(data).decode())


def deploy_as_the_page(ask, arm=ARM, chunk: int = CHUNK) -> dict:
    """Upload just the missing blobs, then select the requested build even on a cache hit."""
    manifest = controller_manifest(arm)
    begun = ask("projects.stage", manifest=manifest)
    assert begun["ok"], begun
    if not begun.get("already_deployed"):
        data = pack_archive(arm)
        digest = manifest["resources"][0]["sha256"]
        if begun["missing"]:
            assert begun["missing"] == [{"sha256": digest, "size": len(data)}]
            for offset in range(0, len(data), chunk):
                reply = put(ask, begun["staging"], data[offset : offset + chunk], digest)
                assert reply["ok"] and reply["received"] == min(offset + chunk, len(data))
                assert reply["complete"] is (offset + chunk >= len(data))
        committed = ask("projects.commit", staging=begun["staging"])
        assert committed["ok"] and committed["project"]["id"] == PROJECT["id"], committed
    loaded = ask("projects.load", **reference(manifest))
    assert loaded["ok"] and loaded["loaded"] == reference(manifest), loaded
    assert loaded["project"]["current_build_id"] == manifest["build_id"]
    return loaded["project"]


class _FramedBus(WireBus):
    """The stand-in page speaks the JSON wire; a robot sample's frame is read here and heard as its event."""

    takes_frames = True

    def __init__(self, held):
        super().__init__()
        self._held = held

    def publish_frame(self, frame, *, expected_connection):
        if self.is_current(expected_connection):
            stream, sample = decode_frame(frame)
            self._held.notices.append({"event": "robot.sample", "stream": stream, "sample": sample})


class Managed:
    """A keeper on a stream and a page at the other end of it, each spun as
    it runs for real. The page can be closed and opened again: the keeper
    takes the next one, as a device does after a reconnect."""

    def __init__(self, root: Path, **options) -> None:
        self.bus = _FramedBus(self)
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

    def deploy(self, arm=ARM, chunk: int = CHUNK) -> dict:
        return deploy_as_the_page(self.ask, arm, chunk)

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
    assert reply["capabilities"]["pause"] is False  # no web simulation attached
    assert reply["version"] == manage.__version__ and reply["python"] == ".".join(map(str, sys.version_info[:3]))
    assert (reply["projects"], reply["run"], reply["chunk"]) == ([], None, CHUNK)
    assert reply["root"].endswith("serve")
    assert reply["runtime"]["python"] == reply["python"]
    assert reply["runtime"]["sdk"]
    assert reply["runtime"]["kernel"] == "python"


def test_a_project_is_deployed_in_chunks_known_by_its_digest_and_only_once(managed):
    record = managed.deploy(chunk=700)
    release, = record["releases"]
    assert release == {
        "build_id": START["build_id"], "resources": MANIFEST["resources"], "created_at": release["created_at"],
        "execution_kind": "controller", "project_digest": MANIFEST["project_digest"], "name": PROJECT["name"],
    }
    assert record == {**PROJECT, "current_build_id": START["build_id"], "state": "deployed", "releases": [release]}
    status = managed.ask("status")
    assert managed.ask("projects.list")["projects"] == status["projects"] == [record]
    root = Path(status["root"])
    assert (root / "objects" / f"{SHA}.bin").read_bytes() == pack_archive(ARM)
    assert not list(root.rglob("main.py"))  # no writable copy at deploy time
    again = managed.ask("projects.stage", manifest=MANIFEST)
    assert again == {"id": again["id"], "ok": True, "already_deployed": True, "project": record}
    assert not list((root / "staging").iterdir())


def test_a_deployment_that_is_not_whole_as_announced_is_refused_and_leaves_nothing(managed):
    ask = managed.ask
    root = Path(ask("status")["root"])
    staging = ask("projects.stage", manifest=MANIFEST)["staging"]
    data = pack_archive(ARM)
    assert not ask("blob.put", staging=staging, sha256=SHA, data="!?")["ok"]
    assert not put(ask, staging, data, "0" * 64)["ok"]
    assert "overflows" in put(ask, staging, data + b"x")["error"]
    assert "SHA-256" in put(ask, staging, b"x" * len(data))["error"]
    assert put(ask, staging, data[:10])["received"] == 10
    assert "not fully uploaded" in ask("projects.commit", staging=staging)["error"]
    assert not ask("projects.list")["projects"]

    # Each upload has its own identity. Cancelling one cannot finish or erase the other.
    other = ask("projects.stage", manifest=MANIFEST)["staging"]
    assert other != staging and put(ask, other, data[:4])["received"] == 4
    assert ask("projects.cancel", staging=staging)["cancelled"]
    assert not put(ask, staging, data)["ok"]
    assert not ask("projects.commit", staging=staging)["ok"]
    assert put(ask, other, data[4:])["complete"]
    assert ask("projects.cancel", staging=other)["cancelled"]
    assert not put(ask, None, data)["ok"]
    assert ask("status")["projects"] == []
    assert all(not list((root / name).iterdir()) for name in ("staging", "projects", "objects"))


def gzipped(data: bytes, *, level=9) -> str:
    """A chunk as a page sends it with ``encoding: "gzip"``: one member, in base64."""
    return base64.b64encode(gzip.compress(data, compresslevel=level, mtime=0)).decode()


def put_gzip(ask, staging, chunk=None, **extra):
    """``blob.put`` with its chunk compressed, as a page that was told ``gzipUpload`` sends it;
    ``data`` and ``encoding`` are given as they are instead."""
    return ask("blob.put", **{"staging": staging, "sha256": SHA, "encoding": "gzip",
                              "data": gzipped(chunk) if chunk is not None else "", **extra})


def test_a_chunk_may_travel_as_one_gzip_member_and_the_store_sees_the_chunk(managed):
    ask = managed.ask
    status = ask("status")
    capabilities = status["capabilities"]
    assert (capabilities["stagedDeploy"], capabilities["gzipUpload"]) == (1, 1)
    assert status["chunk"] == CHUNK  # what a page cuts its chunks to, before it compresses them
    staging = ask("projects.stage", manifest=MANIFEST)["staging"]
    data = pack_archive(ARM)
    assert ask("projects.stage", manifest=MANIFEST)["missing"] == [{"sha256": SHA, "size": len(data)}]
    # Raw and compressed chunks mix on one blob; the digest and the progress are of the raw bytes.
    reply = put_gzip(ask, staging, data[:1000])
    assert reply["ok"] and (reply["received"], reply["complete"]) == (1000, False), reply
    # More than the blob holds from here is refused before anything is written, as a raw chunk's is.
    assert "overflows" in put_gzip(ask, staging, data[1000:] + b"x")["error"]
    reply = put(ask, staging, data[1000:2000])
    assert reply["received"] == 2000
    reply = put_gzip(ask, staging, data[2000:])
    assert reply["ok"] and (reply["received"], reply["complete"]) == (len(data), True), reply
    # The blob is in the store: a compressed put of it to another staging answers as a raw one does.
    other = ask("projects.stage", manifest=MANIFEST)["staging"]
    # What the store refuses of a chunk, it refuses of a compressed one: undeclared, unknown staging.
    assert "not declared" in put_gzip(ask, other, b"x", sha256="0" * 64)["error"]
    assert "staging" in put_gzip(ask, "0" * 32, b"x")["error"]
    again = put_gzip(ask, other, data[:5])
    assert again["ok"] and (again["received"], again["complete"]) == (len(data), True), again
    assert ask("projects.cancel", staging=other)["cancelled"]
    committed = ask("projects.commit", staging=staging)
    assert committed["ok"], committed
    root = Path(status["root"])
    assert (root / "objects" / f"{SHA}.bin").read_bytes() == data


def test_a_member_that_is_not_one_whole_gzip_member_of_a_chunk_is_refused_and_changes_nothing(managed):
    ask = managed.ask
    staging = ask("projects.stage", manifest=MANIFEST)["staging"]
    data = pack_archive(ARM)
    member = gzip.compress(data, mtime=0)
    encoded = lambda raw: base64.b64encode(raw).decode()  # noqa: E731
    cases = [
        # Another encoding, or none at all: never guessed at, never taken as raw.
        *[(('encoding',), dict(encoding=value)) for value in ("br", "GZIP", None, 1, "identity", "")],
        # Not base64.
        (("base64",), dict(data=gzipped(data)[:20] + "!" + gzipped(data)[21:])),
        # Beyond the chunk limit, from a member far smaller than what it holds.
        (("beyond the chunk limit",), dict(data=gzipped(b"\0" * (artifacts.MAX_CHUNK_BYTES + 1), level=1))),
        # A member that holds nothing.
        (("nonempty",), dict(data=gzipped(b""))),
        # Not the gzip format: a zlib stream, or a header naming no method it knows.
        (("corrupt", "header check"), dict(data=encoded(zlib.compress(data)))),
        (("corrupt", "compression method"), dict(data=encoded(b"\x1f\x8b\x07" + b"\0" * 12))),
        # Its trailer says otherwise: the checksum, and the length.
        (("corrupt", "data check"), dict(data=encoded(member[:-8] + bytes([member[-8] ^ 1]) + member[-7:]))),
        (("corrupt", "length check"), dict(data=encoded(member[:-1] + bytes([member[-1] ^ 1])))),
    ]
    for cut in (10, len(member) // 2, len(member) - 9, len(member) - 1):
        cases.append((("exactly one whole gzip member",), dict(data=encoded(member[:cut]))))
    cases.append((("exactly one whole gzip member",), dict(data="")))
    # A second member after the first, or any byte at all.
    cases += [
        (("exactly one whole gzip member",), dict(data=encoded(member + gzip.compress(b"x", mtime=0)))),
        (("exactly one whole gzip member",), dict(data=encoded(member + b"\0"))),
        (("exactly one whole gzip member",), dict(data=encoded(member + b"x"))),
    ]
    for expected, request in cases:
        reply = put_gzip(ask, staging, **request)
        assert not reply["ok"] and all(part in reply["error"] for part in expected), (request, reply)
    assert not ask("projects.commit", staging=staging)["ok"]
    assert not list(Path(ask("status")["root"], "objects").iterdir())
    # Nothing of a refused member reached the blob: the upload goes on from where it was.
    assert put(ask, staging, data[:7])["received"] == 7
    assert put_gzip(ask, staging, data[7:])["complete"]


def test_the_member_may_be_as_long_as_a_chunk_that_did_not_compress(managed, monkeypatch):
    ask = managed.ask
    staging = ask("projects.stage", manifest=MANIFEST)["staging"]
    monkeypatch.setattr(manage, "MAX_CHUNK_BYTES", 1024)
    # Deflate stores incompressible data in blocks with headers of their own: the member is
    # longer than its chunk, and is taken as its raw form would be.
    received = 0
    for size in (1024, 1023, 1):
        reply = put_gzip(ask, staging, os.urandom(size))
        assert reply["ok"], reply
        received += size
        assert (reply["received"], reply["complete"]) == (received, False)
    too_long = base64.b64encode(os.urandom(1024 + manage.GZIP_OVERHEAD + 3)).decode()
    assert "within the chunk limit" in put_gzip(ask, staging, data=too_long)["error"]
    assert "beyond the chunk limit" in put_gzip(ask, staging, b"\0" * 1025)["error"]
    reply = put_gzip(ask, staging, b"\0" * 1024)
    assert reply["received"] == received + 1024


def test_reconnecting_cannot_continue_or_commit_the_previous_pages_upload(managed):
    ask = managed.ask
    staging = ask("projects.stage", manifest=MANIFEST)["staging"]
    assert put(ask, staging, pack_archive(ARM))["complete"]
    managed.disconnect()
    managed.connect()
    assert not ask("projects.commit", staging=staging)["ok"]
    assert not put(ask, staging, b"x")["ok"]
    assert not ask("projects.cancel", staging=staging)["ok"]
    assert not ask("projects.list")["projects"]
    assert managed.deploy()["current_build_id"] == START["build_id"]


def test_controller_manifest_is_checked_before_accepting_any_upload(managed):
    entry, = MANIFEST["resources"]
    for changed in [
        {"project": {**PROJECT, "id": "../out"}}, {"project": {**PROJECT, "name": ""}},
        {"schema": True}, {"backend": "onnxruntime"}, {"project_digest": "zz"},
        {"control_hz": 50.5}, {"physics_hz": False}, {"resources": []}, {"resources": [entry, entry]},
        *({"resources": [{**entry, **invalid}]} for invalid in [
            {"sha256": "zz"}, {"path": "../out"}, {"kind": "model"}, {"id": "not-project"},
            {"size": 0}, {"size": 512 * 1024 * 1024 + 1}, {"config": {"files": True}},
            {"config": {"files": 0}}, {"config": {"files": 4097}},
        ]),
    ]:
        manifest = {**MANIFEST, **changed}
        manifest["build_id"] = build_digest(manifest)
        refused = managed.ask("projects.stage", manifest=manifest)
        assert refused["ok"] is False and not refused["error"].startswith("the service failed"), changed
    assert not managed.ask("projects.stage", manifest={**MANIFEST, "build_id": SHA})["ok"]
    assert not managed.ask("projects.list")["projects"]


def test_invalid_archives_cannot_be_committed_even_with_a_matching_digest(managed):
    for data, reason in [
        (pack_archive(ARM[:2]), "file count"),
        (pack_archive([*ARM[1:], ("other.txt", b"x")]), "main.py"),
        (pack_archive([ARM[0], ARM[2], ("other.txt", b"x")]), "controller.py"),
        (an_archive(a_file("main.py"), a_file("controller.py"), a_file("../out")), "../out"),
        (an_archive(a_file("main.py"), a_file("controller.py"), a_file("main.py/a")), "conflict"),
        (an_archive(a_file("main.py/a"), a_file("controller.py"), a_file("main.py")), "conflict"),
        (b"not an archive", "not an archive"),
    ]:
        manifest = controller_manifest(data=data)
        staging = managed.ask("projects.stage", manifest=manifest)["staging"]
        assert put(managed.ask, staging, data, manifest["resources"][0]["sha256"])["complete"]
        refused = managed.ask("projects.commit", staging=staging)
        assert refused["ok"] is False and reason in refused["error"], refused
        assert managed.ask("projects.cancel", staging=staging)["cancelled"]
    assert not managed.ask("status")["projects"]


def test_a_run_is_started_on_what_is_deployed_and_its_end_is_told(managed):
    managed.deploy()
    refused = managed.ask("start", project_id="nothing-here", build_id=START["build_id"], seconds=1)
    assert refused["ok"] is False and "not deployed" in refused["error"]

    reply = managed.ask("start", **START, seconds=0.3, timeout=2.0)
    run = reply["run"]
    assert reply["ok"] and run["state"] == "running" and run["id"] == 1
    assert (run["project"], run["seconds"], run["name"]) == ("omo-arm", 0.3, "OMO arm")
    assert (run["build_id"], run["project_digest"]) == (START["build_id"], MANIFEST["project_digest"])
    assert "sha256" not in run
    assert run["started_at"] <= time.time() and run["pid"] > 0
    assert managed.ask("status")["run"]["state"] == "running"

    # Only one at a time.
    refused = managed.ask("start", **START, seconds=1)
    assert refused["ok"] is False and "a run is going (run 1)" in refused["error"]

    # Where the default placed the controller is the run's first line; what the host printed is
    # read from a line on.
    soon(lambda: len(managed.ask("log")["lines"]) >= 3)
    assert managed.ask("log", max=1)["lines"][0][1].startswith("omo-affinity: auto requested, ")
    log = managed.ask("log", after=2, max=1)
    assert log["run"] == 1 and log["lines"][0][0] == 2
    assert log["lines"][0][1].startswith("adapter: ")

    told = managed.hear("run.ended")
    ended = told["run"]
    assert ended["state"] == "ended" and ended["ended"] == "finished" and ended["by"] is None
    assert ended["exit_code"] == 0 and ended["signal"] is None
    assert ended["runtime"] == managed.ask("status")["runtime"]
    assert ended["reason"] == "standby" and 0.3 <= ended["wall"] < 3
    assert [line[1].split(":")[0] for line in ended["lines"]] == [
        "omo-affinity", "OMO arm", "adapter", "ran 0.3 s", "host", "joints",
    ]
    assert managed.ask("status")["run"] == ended

    # On disk, as the page that comes back reads it.
    root = Path(managed.ask("status")["root"])
    assert json.loads((root / "runs" / "1.json").read_text(encoding="utf-8")) == ended
    assert (root / "runs" / "1.log").read_text(encoding="utf-8").count("\n") == 6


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
        held.ask("start", **START, seconds=0.1)
        ended = held.hear("run.ended")["run"]
        assert (ended["ended"], ended["exit_code"], ended["reason"]) == (
            "crashed" if code == 3 else "failed", code, reason,
        ), script
        held.close()


@pytest.mark.parametrize("after", [(1, 0), (1, 1), (2, 0), None])
def test_cancel_before_first_control_requires_an_unchanged_idle_page(tmp_path, after):
    class Simulation:
        marker = (1, 0)

        def idle_marker(self):
            return self.marker

        def check_ready(self):
            pass

        def status(self):
            return {"ready": True}

    simulation = Simulation()
    held = Managed(tmp_path, command=a_host("import time; time.sleep(30)"), simulation=simulation)
    try:
        held.connect()
        held.deploy()
        assert held.ask("start", **START)["ok"]
        simulation.marker = after
        ended = held.ask("stop")["run"]
        if after == (1, 0):
            assert ended["cancelled_before_control"] and ended["ended"] == "stopped"
            assert ended["stop_confirmed"] is None
        else:
            assert "cancelled_before_control" not in ended
            assert ended["ended"] == "failed" and ended["stop_confirmed"] is False
    finally:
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
        run = held.ask("start", **START, seconds=30)["run"]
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
        run = held.ask("start", **START, seconds=30)["run"]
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


@pytest.mark.parametrize(("duration", "flags"), [(None, ["--until-stopped"]), (0.5, ["--seconds", "0.5"])])
def test_ros_and_wire_hosts_receive_the_same_duration_and_transport_timeout(tmp_path, monkeypatch, duration, flags):
    from omo.ros import serve

    command = manage.host_command(tmp_path, duration, 2.5)
    assert command[command.index(str(tmp_path)) + 1:] == [*flags, "--timeout", "2.5", "--namespace", "/omo"]

    def inspect(bus, wire, root, **options):
        command = options["command"](tmp_path, duration, 2.5)
        assert bus is None and "--to" not in command
        assert command[command.index(str(tmp_path)) + 1:] == [*flags, "--timeout", "2.5"]
        return 0

    monkeypatch.setattr(serve, "_run_service", inspect)
    assert serve.run(("127.0.0.1", 0), tmp_path, local=True) == 0


def test_omitting_duration_starts_no_deadline_timer_and_allows_stop_after_reconnect(tmp_path, monkeypatch):
    script = "import sys, time; print(sys.argv[1:]); time.sleep(60)"
    held = Managed(tmp_path, command=a_host(script), grace=0.0)
    timers = []
    timer = threading.Timer

    def observe(delay, callback, *args, **kwargs):
        if callback == held.keeper._overdue:
            timers.append(delay)
        return timer(delay, callback, *args, **kwargs)

    monkeypatch.setattr(threading, "Timer", observe)
    try:
        held.connect()
        held.deploy()
        run = held.ask("start", **START, timeout=2.5)["run"]
        assert run["state"] == "running" and run["seconds"] is None
        soon(lambda: held.ask("log")["printed"] > 1)  # the placement's line, then the host's
        assert held.ask("log")["lines"][-1][1] == "['None', '2.5']"
        assert not timers
        held.disconnect()
        held.connect()
        assert held.ask("status")["run"] == run
        ended = held.ask("stop")["run"]
        assert (ended["id"], ended["ended"], ended["by"]) == (run["id"], "stopped", "page")
        assert ended["seconds"] is None and not held.keeper.running
        assert held.hear("run.ended")["run"] == ended
    finally:
        held.close()


def test_a_run_past_its_time_and_the_grace_is_made_to_end(tmp_path):
    held = Managed(tmp_path / "late", command=a_host("import time; time.sleep(60)"), grace=0.5)
    held.connect()
    held.deploy()
    held.ask("start", **START, seconds=0.2)
    ended = held.hear("run.ended")["run"]
    assert (ended["ended"], ended["by"], ended["wall"] < 4) == ("killed", "watchdog", True)
    assert ended["reason"] == "ended by signal 15"
    held.close()


def test_a_run_outlives_the_link_and_the_page_that_comes_back_reads_how_it_ended(tmp_path):
    held = Managed(tmp_path / "back", command=a_host(SAYS_IT_ALL), grace=5.0)
    held.connect()
    held.deploy()
    run = held.ask("start", **START, seconds=0.4)["run"]
    held.disconnect()  # the link dropped under the run
    soon(lambda: held.sent)  # the run ended, and its end was said — to nobody

    held.connect()
    status = held.ask("status")
    assert status["run"]["id"] == run["id"]
    assert status["run"]["ended"] == "finished" and status["run"]["lines"][-1][1] == "joints: joint0=+0.000000"
    assert held.notices == []  # nothing of the run is told again to a page that was not there
    log = held.ask("log")
    assert log["printed"] == 6 and len(log["lines"]) == 6  # the placement's line, then the host's five
    assert log["lines"][0][1].startswith("omo-affinity: auto requested, ")
    assert held.ask("log", after=5)["lines"] == [[5, "joints: joint0=+0.000000"]]
    assert held.ask("log", after=5, max=1)["lines"][-1][0] == 5
    # A stop for a run that is long over says so, and starts nothing.
    assert held.ask("stop")["run"]["ended"] == "finished"
    assert held.ask("projects.stage", manifest=MANIFEST)["already_deployed"]
    held.close()

    # The service restarted: what it had is still there, and the last run is on record.
    again = Managed(tmp_path / "back", command=a_host(SAYS_IT_ALL))
    again.connect()
    assert again.ask("status")["projects"] == status["projects"]
    assert again.ask("status")["run"]["ended"] == "finished"
    assert again.ask("start", **START, seconds=0.2)["run"]["id"] == 2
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
    assert held.ask("projects.stage", manifest=MANIFEST)["missing"]
    assert held.ask("start", **START, seconds=1)["ok"] is False  # nothing deployed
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
    for op in ("deploy.begin", "deploy.chunk", "deploy.end"):
        assert "no such request" in managed.ask(op)["error"]
    managed.deploy()
    for said, why in [
        ({**START, "seconds": None}, "seconds must be"),
        ({**START, "seconds": 0}, "seconds must be"),
        ({**START, "seconds": manage.MAX_SECONDS + 1}, "seconds must be"),
        ({**START, "timeout": 0}, "timeout must be"),
        ({**START, "mode": "real"}, "only starts simulations"),
        ({**START, "seconds": 1, "timeout": 0}, "timeout must be"),
        ({"project": PROJECT["id"], "seconds": 1, "sha256": SHA}, "build_id"),
        ({**START, "seconds": 1, "sha256": SHA}, "build_id"),
        ({"project_id": PROJECT["id"], "seconds": 1}, "build_id must be"),
        ({"build_id": START["build_id"], "seconds": 1}, "project_id must be"),
        ({**START, "seconds": 1, "build_id": "abc"}, "build_id must be"),
        ({**START, "seconds": 1, "build_id": SHA}, "not deployed"),
        ({**START, "seconds": 1, "build_id": MANIFEST["project_digest"]}, "not deployed"),
        ({**START, "seconds": 1, "mode": "real"}, "only starts simulations"),
    ]:
        refused = managed.ask("start", **said)
        assert refused["ok"] is False and why in refused["error"], refused
    for op in ("projects.load", "projects.remove"):
        assert not managed.ask(op, project_id=PROJECT["id"])["ok"]
        assert not managed.ask(op, **START, sha256=SHA)["ok"]
    assert managed.ask("status")["run"] is None
    assert managed.ask("start", **START, seconds=0.1)["run"]["build_id"] == START["build_id"]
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


@pytest.mark.parametrize("duration", [{}, {"seconds": 30}])
def test_closing_the_service_ends_a_run_that_is_going(tmp_path, duration):
    held = Managed(tmp_path / "closed", command=a_host("import time; time.sleep(30)"))
    held.connect()
    held.deploy()
    held.ask("start", **START, **duration)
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
    runner = {"of": a_host(SAYS_IT_ALL + """print('omo-result: {"stop_confirmed":true,"released":false}')""")}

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
        # No command or sample can cross before the model handshake.
        page.publish(STATE, '{"sequence": 7}')
        side.publish("command", '{"frame": 1}')
        side.spin(0.03)
        page.spin(0.03)
        assert not states and not commands
        assert not ask("status")["simulation"]["ready"]
        from omo.contract import AdapterInfo, CommandFrame, InputStatus, RobotState
        from omo.transport import encode_frame, encode_info, encode_state

        info = AdapterInfo.browser(nq=1, nv=1, nu=1, control_period=0.02, timestep=0.005)
        sample = RobotState("sim", 1, 0, 0, "idle", (), (InputStatus("simulation", True),),
                            qpos=(0.0,), qvel=(0.0,))
        page.publish("info", encode_info(info), keep=True)
        page.publish(STATE, encode_state(sample))
        for _ in range(50):
            side.spin(0.02)
            if states:
                break
        assert states and json.loads(states[0])["generation"] == 1
        frame = CommandFrame("sim", 1, "example", "c", "task", 1, 0.04,
                             mode="botlab", output={"ctrl": [0.0]})
        side.publish(COMMAND, encode_frame(frame))
        until(lambda: commands)
        assert commands[0] == encode_frame(frame)

        # Management, on the same stream.
        status = ask("status")
        assert status["ok"] and status["service"] == "omo" and status["root"] == str(root)
        assert status["capabilities"]["pause"] is True
        assert status["ros_version"] == 2
        assert (status["ros"], status["projects"], status["run"]) == (os.environ.get("ROS_DISTRO"), [], None)
        record = deploy_as_the_page(ask)
        assert record["current_build_id"] == START["build_id"]
        assert ask("status")["projects"] == [record]

        # A run on it, its end told on the same stream.
        run = ask("start", **START, seconds=0.3)["run"]
        assert run["state"] == "running"
        until(lambda: notices)
        assert notices[0]["event"] == "run.ended"
        assert (notices[0]["run"]["id"], notices[0]["run"]["ended"]) == (run["id"], "finished")

        # What is going when the service ends does not outlive it.
        runner["of"] = a_host("import time; time.sleep(30)")
        run = ask("start", **START, seconds=30)["run"]
        assert run["state"] == "running"
    finally:
        if wires:
            wires[0].close()  # the stream's end: the service's own follows
        thread.join(15)
        page.close()
    assert ended == {"code": 0}
    assert made[0].destroyed
    record = json.loads((root / "runs" / "2.json").read_text(encoding="utf-8"))
    assert (record["state"], record["ended"], record["by"]) == ("ended", "failed", "service")
    assert record["stop_confirmed"] is False


def test_cached_version_survives_restart_and_host_inherits_namespace(managed, tmp_path):
    first = managed.deploy()
    second = managed.deploy(SECOND)
    other = controller_manifest(SECOND)
    assert first["current_build_id"] != second["current_build_id"] == other["build_id"]

    # Staging cached A while B is selected must not silently change the selection.
    found = managed.ask("projects.stage", manifest=MANIFEST)
    assert found["already_deployed"] and found["project"] == second
    assert managed.ask("status")["projects"] == [second]
    selected = managed.deploy()
    assert selected["current_build_id"] == first["current_build_id"]
    assert selected["releases"] == second["releases"]
    root = tmp_path / "serve"
    assert ControllerStore(root).list() == [selected]

    # An explicit B launch reads B's bytes, with A still selected.
    run = managed.ask("start", **reference(other), seconds=0.5)["run"]
    assert (run["build_id"], run["project_digest"]) == (other["build_id"], other["project_digest"])
    assert json.loads((root / "runs/1.json").read_text())["state"] == "running"
    workspace, = (root / "runs").glob("controller-*")
    assert {str(f.relative_to(workspace)): f.read_bytes() for f in workspace.rglob("*") if f.is_file()} == dict(SECOND)
    assert not managed.ask("projects.remove", **reference(other))["ok"]
    assert managed.ask("status")["projects"] == [selected]
    managed.hear("run.ended")
    assert not workspace.exists()
    assert managed.ask("projects.remove", **reference(other))["removed"]
    assert managed.ask("projects.list")["projects"] == [first]
    assert not managed.ask("start", **reference(other), seconds=1)["ok"]
    keeper = Keeper(None, tmp_path, namespace="/lab")
    assert keeper._command(tmp_path, 0.5, 3.0)[-2:] == ["--namespace", "/lab"]


def test_cached_blob_is_shared_until_its_last_release_is_removed(managed):
    managed.deploy()
    # A different display name changes the build while preserving the archive.
    renamed = {**MANIFEST, "project": {**PROJECT, "name": "Renamed arm"}}
    renamed["build_id"] = build_digest(renamed)
    begun = managed.ask("projects.stage", manifest=renamed)
    assert begun["missing"] == []
    assert managed.ask("projects.commit", staging=begun["staging"])["ok"]
    assert managed.ask("projects.load", **reference(renamed))["project"]["name"] == "Renamed arm"
    store = ControllerStore(Path(managed.ask("status")["root"]))
    assert list(store.objects.iterdir()) == [store.object_path(SHA)]
    assert managed.ask("projects.remove", **reference(renamed))["removed"]
    assert store.current(PROJECT["id"]) == START["build_id"]
    assert store.object_path(SHA).read_bytes() == pack_archive(ARM)
    assert managed.ask("projects.remove", **START)["removed"]
    assert not store.object_path(SHA).exists()
    assert managed.ask("projects.list")["projects"] == []


def test_run_completion_does_not_remove_current_upload(managed):
    managed.deploy()
    managed.ask("start", **START, seconds=0.25)
    other = controller_manifest(SECOND)
    staging = managed.ask("projects.stage", manifest=other)["staging"]
    managed.hear("run.ended")
    assert put(managed.ask, staging, pack_archive(SECOND), other["resources"][0]["sha256"])["complete"]
    assert managed.ask("projects.commit", staging=staging)["ok"]
    assert managed.ask("projects.load", **reference(other))["loaded"] == reference(other)


def test_tampering_is_detected_on_commit_load_cache_hit_and_launch(managed):
    ask = managed.ask
    store = ControllerStore(Path(ask("status")["root"]))
    staging = ask("projects.stage", manifest=MANIFEST)["staging"]
    assert put(ask, staging, pack_archive(ARM))["complete"]
    # Substitution with another valid manifest, even when its blob is available.
    changed = {**MANIFEST, "control_hz": 25}
    changed["build_id"] = build_digest(changed)
    (store.staging / staging / "manifest.json").write_text(json.dumps(changed))
    assert "changed" in ask("projects.commit", staging=staging)["error"]
    assert ask("projects.cancel", staging=staging)["cancelled"]
    managed.deploy()
    blob = store.object_path(SHA)
    original = blob.read_bytes()
    blob.write_bytes(original.replace(b"Simulation", b"SimulatioN"))
    assert "SHA-256" in ask("projects.stage", manifest=MANIFEST)["error"]
    assert "SHA-256" in ask("projects.load", **START)["error"]
    assert "SHA-256" in ask("start", **START, seconds=1)["error"]
    assert ask("status")["run"] is None
    blob.write_bytes(original)
    release = store.release_path(**START)
    (release / "manifest.json").write_text(json.dumps(changed))
    assert "does not match" in ask("start", **START, seconds=1)["error"]
    assert not list((store.root / "runs").iterdir())


def test_model_releases_share_the_list_but_are_never_executed_or_removed_as_controllers(managed):
    ask = managed.ask
    store = ControllerStore(Path(ask("status")["root"]))
    model = b"\x08\x08\x3a\x00"  # protobuf with an empty embedded graph
    manifest = controller_manifest(data=model)
    manifest.update(execution_kind="model-service", backend="onnxruntime")
    resource, = manifest["resources"]
    resource.update(kind="model", id="policy", config={})
    manifest["build_id"] = build_digest(manifest)
    assert not ask("projects.stage", manifest=manifest)["ok"]
    store.deploy({"manifest": manifest, "files": {resource["path"]: base64.b64encode(model).decode()}})
    controller = managed.deploy()
    assert len(controller["releases"]) == 2
    assert ask("status")["projects"] == ask("projects.list")["projects"] == store.list() == [controller]
    for operation in ("projects.load", "projects.remove", "start"):
        refused = ask(operation, **reference(manifest), **({"seconds": 1} if operation == "start" else {}))
        assert refused["ok"] is False and "model-service" in refused["error"], refused
    assert not ask("status")["run"] and store.list() == [controller]


def test_old_omo_records_are_recalled_without_treating_an_old_folder_as_a_release(tmp_path):
    old = tmp_path / "projects" / PROJECT["id"]
    (old / SHA).mkdir(parents=True)
    (old / f"{SHA}.json").write_text(json.dumps({"project": PROJECT["id"], "sha256": SHA}))
    (old / "selected").write_text(SHA)
    (tmp_path / "runs").mkdir()
    record = {"id": 3, "project": PROJECT["id"], "sha256": SHA, "state": "ended", "lines": [[0, "saved"]]}
    (tmp_path / "runs/3.json").write_text(json.dumps(record))
    held = Managed(tmp_path, command=a_host(SAYS_IT_ALL))
    try:
        held.connect()
        status = held.ask("status")
        assert status["run"] == record and status["projects"] == []
        assert held.ask("log")["lines"] == record["lines"]
        assert not held.ask("start", **START, seconds=1)["ok"]
        held.deploy()
        assert held.ask("projects.remove", **START)["removed"]
        assert (old / SHA).is_dir() and (old / "selected").read_text() == SHA
        assert held.ask("status")["run"] == record
    finally:
        held.close()


@pytest.mark.parametrize("duration", [{}, {"seconds": 1}])
def test_negative_stop_result_cannot_be_reported_as_finished(tmp_path, duration):
    held = Managed(tmp_path, command=a_host(
        """print('omo-result: {"stop_confirmed":false,"released":false}')"""
    ))
    try:
        held.connect()
        held.deploy()
        held.ask("start", **START, **duration)
        result = held.hear("run.ended")["run"]
        assert result["ended"] == "failed"
        assert result["stop_confirmed"] is False and result["released"] is False
    finally:
        held.close()


def test_split_assets_are_copied_for_each_run_and_cannot_shadow_directories(tmp_path):
    blob = tmp_path / "blob"
    blob.write_bytes(b"abc")
    archive = tmp_path / "project.tar"
    archive.write_bytes(pack_archive(ARM[:2]))
    index = manage.ArchiveIndex()
    assets = {"assets/model": (blob, 3)}
    with archive.open("rb") as stream:
        manage._read_archive(stream, None, index=index, assets=assets)
    folder = tmp_path / "run"
    folder.mkdir()
    index.copy_to(archive, folder)
    assert (folder / "assets/model").read_bytes() == b"abc"
    (folder / "assets/model").write_bytes(b"changed")
    assert blob.read_bytes() == b"abc"
    for names in (("a", "a/b"), ("a/b", "a"), ("main.py/sub",)):
        with archive.open("rb") as stream, pytest.raises(Refused, match="file and directory conflict"):
            manage._read_archive(stream, None, assets=dict.fromkeys(names, (blob, 3)))
