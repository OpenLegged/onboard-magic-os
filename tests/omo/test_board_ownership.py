"""Board ownership: encrypted board channel, browser handoff review and lifecycle approval storage."""

from __future__ import annotations

import base64
import json
import os
import queue
import re
import shlex
import stat
import subprocess
import sys
import threading
import time
from base64 import b64decode
from contextlib import closing
from dataclasses import asdict, replace
from time import monotonic, sleep
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from botlab.hil import protocol
from botlab.hil.wsstream import WebSocketStream

from omo import authority, board_channel, network, ownership_approval, wire
from omo._cli import main
from omo._errors import AuthorityError, OmoError
from omo.adapter.manifest import _validate_profile
from omo.hil.store import ControllerStore
from omo.manage import REPLY, REQUEST, Keeper, pack_archive
from omo.ownership_approval import fingerprint, require_approved
from omo.ros import runtime, serve
from omo.wire import ws
from tests.omo.deployment_fixture import deployment_files, ownership_document, write_deployment
from tests.omo.test_local_hil_run import check_controller_restart
from tests.omo.test_manage import PROJECT, controller_manifest

from .gateway_support import (
    BOARD_TOKEN,
    DEVICE,
    TOKEN,
    Client,
    browser_socket,
    expect_close,
    open_pipe,
    session_socket,
)

# -- board channel ----------------------------------------------------


ADDRESS = "192.168.42.10"
@pytest.fixture
def token_file(tmp_path, request):
    """The board's direct token: the older random one unless a test names its own."""
    path = tmp_path / "direct.token"
    path.write_text(getattr(request, "param", BOARD_TOKEN) + "\n")
    path.chmod(0o600)
    return path


@pytest.fixture
def board(tmp_path, monkeypatch, token_file):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    monkeypatch.setattr(network, "private_addresses", lambda: (ADDRESS,))
    execute = Mock(side_effect=AssertionError("unexpected hardware command"))
    launch = Mock(side_effect=AssertionError("unexpected process launch"))
    monkeypatch.setattr(authority, "run_command", execute)
    monkeypatch.setattr(Keeper, "_launch", launch)
    ready = queue.Queue()
    bind = ws.serve

    def loopback(handler, host, port, **options):
        if host == "127.0.0.1":
            return bind(handler, host, port, **options)
        assert host == ADDRESS and port == server.socket.getsockname()[1]
        listener = bind(handler, "127.0.0.1", 0, **options)
        ready.put(listener.socket.getsockname()[1])
        return listener

    monkeypatch.setattr(ws, "serve", loopback)
    bus = wire.WireBus()
    keeper = Keeper(bus, tmp_path, channel=Mock(), device=DEVICE)
    server = serve._gateway(DEVICE, 0, tmp_path, bus, direct_token_file=token_file)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    keeper.start()
    thread.start()
    try:
        yield SimpleNamespace(ssh=f"ws://127.0.0.1:{server.socket.getsockname()[1]}",
                              direct=f"ws://127.0.0.1:{ready.get(timeout=5)}", bus=bus)
    finally:
        server.shutdown()
        thread.join(timeout=5)
        keeper.close()
        bus.close()
        assert not thread.is_alive()
        execute.assert_not_called()
        launch.assert_not_called()


def released(bus):
    end = time.monotonic() + 5
    while bus.connected:
        assert time.monotonic() < end
        time.sleep(0.01)


def test_one_device_across_both_routes(board, tmp_path):
    with session_socket(board.ssh) as owner, browser_socket(board.direct) as raw:
        direct = Client(raw)
        open_pipe(direct)
        capabilities = ask(direct, "status")["capabilities"]
        assert capabilities["robot_debug"] and not capabilities["hardware_output"]
        fields, _ = review(direct, tmp_path)
        target = {k: fields[k] for k in ("project_id", "build_id")}
        assert not ask(direct, "start", mode="real", **target)["ok"]
        with browser_socket(board.ssh) as other:
            assert expect_close(other) == (1008, "device busy")
        owner.close()  # Revoking SSH must not revoke the direct session.
        assert ask(direct, "projects.list")["projects"]
        old = board.bus.connection
        assert board.bus.paired_browser(old)
    released(board.bus)
    assert not board.bus.paired_browser(old)
    with session_socket(board.ssh), browser_socket(board.ssh) as page:
        open_pipe(page)
        assert ask(page, "status")["capabilities"] == capabilities
        assert fields["build_id"] in json.dumps(ask(page, "projects.list")["projects"])
        assert not ask(page, "ownership.approve", **fields)["ok"]
        with browser_socket(board.direct) as second:
            other = Client(second)
            protocol.send(WebSocketStream(other), {"op": "hello"})
            assert expect_close(second) == (1008, "device busy")
        assert ask(page, "status")["ok"]


def test_direct_review_is_bound_to_the_authenticated_session(board, tmp_path):
    with browser_socket(board.direct) as raw:
        page = Client(raw)
        open_pipe(page)
        fields, _ = review(page, tmp_path)
        assert ask(page, "ownership.approve", **fields)["ok"]
        assert not ask(page, "ownership.approve", **fields)["ok"]
        assert not ask(page, "start", mode="real", confirm_motion=True,
                       project_id=fields["project_id"], build_id=fields["build_id"])["ok"]


def test_no_plaintext_or_privileged_routes(board):
    for kwargs in ({"channel": "session"}, {"channel": "agent"}, {"device": "wrong"},
                   {"origin": None}, {"origin": "null"}, {"headers": [("Authorization", f"Bearer {TOKEN}")]}):
        with browser_socket(board.direct, **kwargs) as raw:
            assert expect_close(raw)[0] == 1008
    with browser_socket(board.direct) as raw:
        raw.send(json.dumps({"type": "gateway-auth", "token": BOARD_TOKEN}))
        assert expect_close(raw)[0] == 1008
    for kwargs in ({"token": TOKEN}, {"origin": "https://other.test"}):
        with browser_socket(board.direct) as raw:
            peer = Client(raw, **kwargs)
            protocol.send(WebSocketStream(peer), {"op": "hello"})
            assert expect_close(raw)[0] == 1008
    assert board.bus.connection == 0


def test_replay_and_changed_records_cannot_reach_the_keeper(board):
    with browser_socket(board.direct) as raw:
        peer = Client(raw)
        open_pipe(peer)
        assert ask(peer, "status")["ok"]
        raw.send(peer.last)
        assert expect_close(raw)[0] == 1008
    released(board.bus)
    with browser_socket(board.direct) as raw:
        Client(raw, challenge=peer.challenge)
        raw.send(peer.last)
        assert expect_close(raw)[0] == 1008
    with browser_socket(board.direct) as raw:
        peer = Client(raw)
        open_pipe(peer)
        raw.send(b"\0" * 37)
        assert expect_close(raw)[0] == 1008


def test_missing_or_untrusted_credential_fails_closed(tmp_path, token_file, monkeypatch):
    for path in (tmp_path / "missing", tmp_path / "link"):
        if path.name == "link":
            path.symlink_to(token_file)
        with pytest.raises(OmoError, match="owner-only"):
            board_channel.read_token(path)
    if os.name == "posix":
        token_file.chmod(0o644)
        with pytest.raises(OmoError, match="owner-only"):
            board_channel.read_token(token_file)
        token_file.chmod(0o600)
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", BOARD_TOKEN[5:])
    with pytest.raises(OmoError, match="differ"):
        serve._gateway(DEVICE, 0, tmp_path, None, direct_token_file=token_file)
    # Any text of the installer's choosing is a token. Only its character set and length are fixed.
    for invalid in ("with space", "a" * 129, "令牌", ""):
        token_file.write_text(invalid)
        with pytest.raises(OmoError, match="owner-only"):
            board_channel.read_token(token_file)


@pytest.mark.parametrize("token_file", ["botworld", "lab-robot.2026+X"], indirect=True)
def test_the_default_and_a_named_token_pair_like_the_older_random_one(board, token_file):
    with browser_socket(board.direct) as raw:
        page = Client(raw, token=token_file.read_text().strip())
        open_pipe(page)
        assert ask(page, "status")["ok"]
        assert ask(page, "status")["capabilities"]["robot_debug"]
        old = board.bus.connection
    released(board.bus)
    assert not board.bus.paired_browser(old)
    with browser_socket(board.direct) as raw:
        # A wrong guess is refused like any other, and the plaintext route stays closed.
        peer = Client(raw, token="botworld1")
        protocol.send(WebSocketStream(peer), {"op": "hello"})
        assert expect_close(raw)[0] == 1008
    with browser_socket(board.direct) as raw:
        raw.send(json.dumps({"type": "gateway-auth", "token": token_file.read_text().strip()}))
        assert expect_close(raw)[0] == 1008
    assert not board.bus.connected


def test_credential_survives_ros_environment_selection(monkeypatch, tmp_path, token_file):
    setup = tmp_path / "setup.bash"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    monkeypatch.setitem(sys.modules, "rclpy", None)
    restart = Mock(side_effect=SystemExit(0))
    monkeypatch.setattr(runtime.os, "execv", restart)
    monkeypatch.setattr(serve, "run", Mock(return_value=0))
    with pytest.raises(SystemExit):
        main(["serve", "--device", DEVICE, "--direct-token-file", str(token_file)])
    cmd = restart.call_args.args[1]
    assert BOARD_TOKEN not in " ".join(cmd)
    assert main(cmd[cmd.index(sys.executable) + 3:]) == 0
    assert serve.run.call_args.kwargs["direct_token_file"] == token_file

def test_botlab_record_vectors(monkeypatch):
    # Keep these in sync with BotLab src/platform/boardChannel.test.ts.
    raw = Mock()
    reply = bytes(range(32, 64))
    monkeypatch.setattr(board_channel.secrets, "token_bytes", lambda size: reply)
    channel = board_channel._Records(raw, BOARD_TOKEN, "board", "https://botlab.example", bytes(range(32)))
    raw.send.assert_called_once_with(reply)
    for request, response in [
        ("ONTxzDZotwt6Ar6SmO6WXS+Xm6g=", "ue1DhyQV6xyQa/Jc8Tu8LLLsb/c="),
        ("TBDEQuXC3IsKjioDuUweJZDDf+A=", "AjgK+YEKpqf3dNugsKEq17Cci0w="),
    ]:
        raw.recv.return_value = b64decode(request)
        data = channel.recv()
        assert data == bytes(range(1, 5))
        channel.send(data)
        assert raw.send.call_args.args == (b64decode(response),)


def test_revoked_lease_blocks_buffered_and_inflight_data():
    stopped = threading.Event()
    records = Mock()
    records.socket.closed = False
    stream = board_channel._PairedStream(records, b"first", stopped)
    assert stream.recv(1) == b"f"
    stopped.set()
    with pytest.raises(OSError, match="session ended"):
        stream.recv(4)
    with pytest.raises(OSError, match="session ended"):
        stream.sendall(b"late")
    records.send.assert_not_called()
    stopped.clear()
    assert stream.recv(4) == b"irst"

    def revoke(timeout):
        stopped.set()
        return b"stale"

    records.recv.side_effect = revoke
    with pytest.raises(OSError, match="session ended"):
        stream.recv(5)


@pytest.mark.skipif(os.name != "posix", reason="board lifecycle requires a POSIX lock")
def test_deploy_restart_and_handoff_over_encrypted_channel(tmp_path, monkeypatch, token_file):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    monkeypatch.setattr(network, "private_addresses", lambda: (ADDRESS,))
    started, ready = queue.Queue(), queue.Queue()
    create, bind = serve._gateway, ws.serve

    def capture(*args, **kwargs):
        server = create(*args, **kwargs)
        started.put(server)
        return server

    def loopback(handler, host, port, **options):
        if host == "127.0.0.1":
            return bind(handler, host, port, **options)
        assert host == ADDRESS
        listener = bind(handler, "127.0.0.1", 0, **options)
        ready.put(listener.socket.getsockname()[1])
        return listener

    monkeypatch.setattr(serve, "_gateway", capture)
    monkeypatch.setattr(ws, "serve", loopback)
    service = threading.Thread(target=serve.run, args=(("127.0.0.1", 0), tmp_path / "store"),
                               kwargs={"device": DEVICE, "local": True, "direct_token_file": token_file},
                               daemon=True)
    service.start()
    server = started.get(timeout=5)
    try:
        url = f"ws://127.0.0.1:{ready.get(timeout=5)}"
        with browser_socket(url) as raw, closing(wire.WireBus()) as bus:
            client = Client(raw)
            open_pipe(client)
            bus.attach(WebSocketStream(client))
            check_controller_restart(tmp_path, bus, monkeypatch, handoff=True)
    finally:
        server.shutdown()
        service.join(timeout=10)
        assert not service.is_alive()

# -- browser ownership ------------------------------------------------


@pytest.fixture
def approval_board(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    execute = Mock(side_effect=AssertionError("review ran a board command"))
    launch = Mock(side_effect=AssertionError("approval launched the controller"))
    monkeypatch.setattr(authority, "run_command", execute)
    monkeypatch.setattr(Keeper, "_launch", launch)
    bus = wire.WireBus()
    keeper = Keeper(bus, tmp_path)
    server = serve._gateway(DEVICE, 0, tmp_path, bus)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    keeper.start()
    thread.start()
    try:
        yield f"ws://127.0.0.1:{server.socket.getsockname()[1]}", server.gateway
    finally:
        server.shutdown()
        thread.join(timeout=5)
        keeper.close()
        bus.close()
        assert not thread.is_alive()
        execute.assert_not_called()
        launch.assert_not_called()


@pytest.fixture
def page(approval_board):
    url, _ = approval_board
    with session_socket(url), browser_socket(url) as ws:
        open_pipe(ws)
        yield ws


def ask(ws, op, **params):
    ws.send(wire.encode(REQUEST, json.dumps({"op": op, "id": 1, **params})))
    topic, text, _ = wire.decode(bytearray(ws.recv(timeout=5)))
    reply = json.loads(text)
    assert topic == REPLY and reply["id"] == 1
    return reply


def review(ws, root):
    doc = ownership_document()
    doc["lifecycle"]["on_start"][0]["command"].append("a single argument with spaces")
    target = {"project_id": ID, "build_id": deploy(root, doc)["build_id"]}
    ownership = _validate_profile(doc).lifecycle
    response = ask(ws, "start", **target, approve=True)
    assert not response["ok"] and response["code"] == "ownership_required"
    fields = response["review"]
    assert fields.pop("lifecycle") == json.loads(json.dumps(asdict(ownership)))
    assert re.fullmatch("[0-9a-f]{64}", fields["challenge"])
    assert fields == {**target, "fingerprint": fingerprint(ID, ownership), "challenge": fields["challenge"]}
    assert not (root / ".ownership-approvals").exists()
    return fields, doc


def test_paired_review_confirms_only_the_handoff_and_cannot_be_replayed(page, tmp_path):
    fields, doc = review(page, tmp_path)
    assert ask(page, "status")["run"] is None
    response = ask(page, "ownership.approve", **fields)
    assert response == {
        "ok": True, "id": 1, "approved": True, "project_id": ID,
        "build_id": fields["build_id"], "fingerprint": fields["fingerprint"],
    }
    require_approved(tmp_path, ID, _validate_profile(doc).lifecycle)
    assert ask(page, "status")["run"] is None
    assert not ask(page, "ownership.approve", **fields)["ok"]


@pytest.mark.parametrize("forged", [
    {"project_id": "different"}, {"build_id": "0" * 64}, {"fingerprint": "0" * 64},
    {"challenge": "0" * 64}, {"lifecycle": {"on_start": []}},
])
def test_mismatched_confirmation_consumes_review(page, tmp_path, forged):
    fields, _ = review(page, tmp_path)
    assert not ask(page, "ownership.approve", **{**fields, **forged})["ok"]
    assert not ask(page, "ownership.approve", **fields)["ok"]
    assert not (tmp_path / ".ownership-approvals").exists()


def test_changed_selection_invalidates_confirmation_even_for_identical_commands(page, tmp_path):
    fields, doc = review(page, tmp_path)
    # An independent deployment bypasses management's own pending-request invalidation.
    other = deploy(tmp_path, doc, extra=b"# revision")
    assert other["build_id"] != fields["build_id"]
    assert not ask(page, "ownership.approve", **fields)["ok"]
    assert not (tmp_path / ".ownership-approvals").exists()


def test_confirmation_reverifies_the_archive_before_persisting(page, tmp_path):
    fields, _ = review(page, tmp_path)
    archive, = (tmp_path / "objects").glob("*.bin")
    archive.write_bytes(bytes(archive.stat().st_size))
    reply = ask(page, "ownership.approve", **fields)
    assert not reply["ok"] and "SHA-256 verification failed" in reply["error"]
    assert not (tmp_path / ".ownership-approvals").exists()


def test_switching_back_to_original_build_does_not_restore_a_pending_review(page, tmp_path):
    fields, doc = review(page, tmp_path)
    other = deploy(tmp_path, doc, extra=b"# revision")
    for build in [other["build_id"], fields["build_id"]]:
        assert ask(page, "projects.load", project_id=ID, build_id=build)["ok"]
    assert not ask(page, "ownership.approve", **fields)["ok"]
    assert not (tmp_path / ".ownership-approvals").exists()


def test_refresh_on_the_same_ssh_grant_cannot_reuse_a_review(approval_board, tmp_path):
    url, gateway = approval_board
    with session_socket(url):
        with browser_socket(url) as first:
            open_pipe(first)
            fields, _ = review(first, tmp_path)
        deadline = monotonic() + 5
        while True:
            with gateway.lock:
                if gateway.agents[DEVICE].host is None:
                    break
            assert monotonic() < deadline, "previous browser did not release its device"
            sleep(0.01)
        with browser_socket(url) as second:
            open_pipe(second)
            assert not ask(second, "ownership.approve", **fields)["ok"]
            fresh, _ = review(second, tmp_path)
            assert fresh["challenge"] != fields["challenge"]
            assert ask(second, "ownership.approve", **fresh)["ok"]


def test_revocation_during_archive_verification_prevents_saving(approval_board, tmp_path, monkeypatch):
    url, _ = approval_board
    verified, proceed = threading.Event(), threading.Event()
    selected = ownership_approval._selected

    def verify(*args):
        result = selected(*args)
        verified.set()
        assert proceed.wait(5)
        return result

    with session_socket(url) as owner, browser_socket(url) as ws:
        open_pipe(ws)
        fields, _ = review(ws, tmp_path)
        monkeypatch.setattr(ownership_approval, "_selected", verify)
        ws.send(wire.encode(REQUEST, json.dumps({"id": 2, "op": "ownership.approve", **fields})))
        try:
            assert verified.wait(5)
            owner.close()
            assert expect_close(ws)[0] == 1008
        finally:
            proceed.set()
    # Wait for the transaction to end before checking whether it wrote an approval.
    with ControllerStore(tmp_path).transaction():
        assert not (tmp_path / ".ownership-approvals").exists()


def test_native_bearer_connection_cannot_issue_or_confirm_browser_review(approval_board, tmp_path):
    url, _ = approval_board
    with session_socket(url), browser_socket(url, headers=[("Authorization", f"Bearer {TOKEN}")]) as ws:
        # Even a matching Origin header on a native connection is not a browser lease.
        open_pipe(ws)
        doc = ownership_document()
        target = {"project_id": ID, "build_id": deploy(tmp_path, doc)["build_id"]}
        response = ask(ws, "start", **target)
        assert not response["ok"] and "review" not in response
        assert "omo adapter ownership" in response["error"]
        digest = fingerprint(ID, _validate_profile(doc).lifecycle)
        assert not ask(ws, "ownership.approve", **target, fingerprint=digest, challenge="0" * 64)["ok"]
        assert not (tmp_path / ".ownership-approvals").exists()

# -- ownership approval -----------------------------------------------


ID = PROJECT["id"]


def deploy(root, doc, *, extra=b""):
    # A review must never import these files, even for an apparently valid controller.
    files = [("main.py", b"raise AssertionError\n"), ("controller.py", b"raise AssertionError\n" + extra)]
    if doc:
        files.extend(deployment_files(doc))
    manifest = controller_manifest(files)
    store = ControllerStore(root)
    path = manifest["resources"][0]["path"]
    store.deploy({"manifest": manifest, "files": {path: base64.b64encode(pack_archive(files)).decode()}})
    store.select(ID, manifest["build_id"])
    return manifest


def cli(root, *args):
    return main(["adapter", "ownership", ID, "--root", str(root), *args])


@pytest.fixture
def deployment(tmp_path):
    root = tmp_path / "board storage"
    doc = ownership_document()
    deploy(root, doc)
    lifecycle = _validate_profile(doc).lifecycle
    return root, lifecycle, fingerprint(ID, lifecycle)


def test_review_approval_and_revocation_do_not_execute_anything(deployment, capsys, monkeypatch):
    root, lifecycle, sha = deployment
    monkeypatch.setattr(subprocess, "Popen", lambda *a, **k: pytest.fail("executed a command"))
    with pytest.raises(AuthorityError, match="omo adapter ownership"):
        require_approved(root, ID, lifecycle)
    assert cli(root) == 0
    text = capsys.readouterr().out
    assert "Review every command" in text and sha in text and "not approved" in text
    for step in (*lifecycle.on_start, *lifecycle.on_stop):
        assert all(arg in text for arg in step.command)
    assert not (root / ".ownership-approvals").exists()

    assert main(shlex.split(text.splitlines()[-1])[1:]) == 0
    require_approved(root, ID, lifecycle)
    record, = (root / ".ownership-approvals").iterdir()
    assert stat.S_IMODE(record.parent.stat().st_mode) == 0o700
    assert stat.S_IMODE(record.stat().st_mode) == 0o600
    assert record.read_text().strip() == sha
    with pytest.raises(AuthorityError):
        require_approved(root, "different", lifecycle)
    assert sha != fingerprint("different", lifecycle)
    assert cli(root, "--revoke") == 0
    assert not record.exists()
    with pytest.raises(AuthorityError):
        require_approved(root, ID, lifecycle)


def test_changed_commands_require_review_of_the_selected_build(deployment, capsys):
    root, original, sha = deployment
    assert cli(root, "--approve", sha) == 0
    unchanged = deploy(root, ownership_document(), extra=b"# different build")
    require_approved(root, ID, original)
    doc = ownership_document()
    doc["lifecycle"]["on_stop"][0]["command"][-1] = "changed"
    changed = _validate_profile(doc).lifecycle
    deploy(root, doc)
    capsys.readouterr()
    assert cli(root, "--approve", sha) == 1
    assert "Fingerprint mismatch" in capsys.readouterr().err
    with pytest.raises(AuthorityError):
        require_approved(root, ID, changed)
    assert cli(root, "--approve", fingerprint(ID, changed)) == 0
    require_approved(root, ID, changed)
    with pytest.raises(AuthorityError):
        require_approved(root, ID, replace(changed, command_timeout_s=12.0))
    ControllerStore(root).select(ID, unchanged["build_id"])
    with pytest.raises(AuthorityError):
        require_approved(root, ID, original)
    assert cli(root, "--approve", sha) == 0
    require_approved(root, ID, original)


def test_damping_review_shows_output_and_invalidates_on_mapping_change(tmp_path, capsys):
    doc = ownership_document()
    doc["io"]["joint_command"]["topic"] = "/example/joint_command"
    doc["lifecycle"]["on_stop"].insert(0, {"action": "damping", "kd": 1, "duration_s": 0.1})
    deploy(tmp_path, doc)
    plan = write_deployment(tmp_path / "project", doc).lifecycle
    digest = fingerprint(ID, plan)
    assert cli(tmp_path, "--approve", digest) == 0
    review = capsys.readouterr().out
    assert '"damping_topic": "/example/joint_command"' in review
    assert '"damping_joints": 2' in review
    assert plan.damping_profile_sha256 in review
    require_approved(tmp_path, ID, plan)
    doc["joints"]["vendor_map"]["joint1"] = "NewKnee"
    deploy(tmp_path, doc)
    assert cli(tmp_path, "--approve", digest) == 1
    changed = write_deployment(tmp_path / "project", doc).lifecycle
    assert changed.damping_profile_sha256 != plan.damping_profile_sha256
    with pytest.raises(AuthorityError):
        require_approved(tmp_path, ID, changed)


def test_corrupt_archive_cannot_be_approved_but_revocation_still_works(deployment, capsys):
    root, lifecycle, sha = deployment
    assert cli(root, "--approve", sha) == 0
    obj, = (root / "objects").glob("*.bin")
    obj.write_bytes(bytes(obj.stat().st_size))
    assert cli(root, "--approve", sha) == 1
    assert "SHA-256 verification failed" in capsys.readouterr().err
    assert cli(root, "--revoke") == 0
    with pytest.raises(AuthorityError):
        require_approved(root, ID, lifecycle)


@pytest.mark.parametrize("project_id", ["../outside", "a/name", "", "a" * 81])
def test_invalid_id_is_refused(deployment, project_id):
    root, lifecycle, _ = deployment
    with pytest.raises(AuthorityError, match="Invalid project ID"):
        require_approved(root, project_id, lifecycle)
    assert main(["adapter", "ownership", project_id, "--root", str(root), "--revoke"]) == 1


def test_no_profile_cannot_be_approved(tmp_path):
    deploy(tmp_path, None)
    assert cli(tmp_path, "--approve", "a" * 64) == 1
    assert not (tmp_path / ".ownership-approvals").exists()


def test_default_store_and_unfinished_profile(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("HOME", str(tmp_path))
    doc = ownership_document()
    doc["lifecycle"]["on_start"][0]["command"] = None
    deploy(tmp_path / "botlab", doc)
    assert main(["adapter", "ownership", ID]) == 1
    assert "on_start[0].command" in capsys.readouterr().err
    doc = ownership_document()
    doc["lifecycle"]["on_start"][0]["command"].append("spaces \x1b[0m and\nnewlines")
    deploy(tmp_path / "botlab", doc)
    assert main(["adapter", "ownership", ID]) == 0
    text = capsys.readouterr().out
    assert "spaces \\u001b[0m and\\nnewlines" in text
    assert f"omo adapter ownership {ID} --approve" in text


def test_failed_atomic_replacement_preserves_the_previous_approval(deployment, monkeypatch):
    root, original, sha = deployment
    assert cli(root, "--approve", sha) == 0
    doc = ownership_document()
    doc["lifecycle"]["on_start"].reverse()
    changed = _validate_profile(doc).lifecycle
    deploy(root, doc)

    def interrupt(*args):
        raise OSError("interrupted")

    monkeypatch.setattr(os, "replace", interrupt)
    assert cli(root, "--approve", fingerprint(ID, changed)) == 1
    require_approved(root, ID, original)
    with pytest.raises(AuthorityError):
        require_approved(root, ID, changed)
    assert len(list((root / ".ownership-approvals").iterdir())) == 1


@pytest.mark.parametrize("kind", ["file_mode", "dir_mode", "link", "parent_link", "hard_link"])
def test_unsafe_approval_fails_closed(deployment, kind):
    root, lifecycle, sha = deployment
    assert cli(root, "--approve", sha) == 0
    record, = (root / ".ownership-approvals").iterdir()
    if kind == "file_mode":
        record.chmod(0o666)
    elif kind == "dir_mode":
        record.parent.chmod(0o755)
    elif kind == "hard_link":
        os.link(record, root / "second")
    else:
        target = record if kind == "link" else record.parent
        target.symlink_to(target.rename(root / "other"))
    with pytest.raises(AuthorityError, match="Unsafe"):
        require_approved(root, ID, lifecycle)
    assert cli(root, "--approve", sha) == 1


def test_board_hints_use_the_installed_executable_even_when_not_in_path(deployment, tmp_path, monkeypatch, capsys):
    root, lifecycle, sha = deployment
    monkeypatch.setenv("HOME", str(tmp_path))
    installed = tmp_path / ".omo/runtime/current/bin/omo"
    installed.parent.mkdir(parents=True)
    installed.touch()
    with pytest.raises(AuthorityError) as error:
        require_approved(root, ID, lifecycle)
    assert str(installed) in str(error.value)
    assert cli(root) == 0
    command = shlex.split(capsys.readouterr().out.splitlines()[-1])
    assert command[0] == str(installed) and command[-1] == sha
