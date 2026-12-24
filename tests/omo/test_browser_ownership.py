"""Controller handoff approval over the board's local SSH-paired WebSocket."""

import json
import re
import threading
from dataclasses import asdict
from time import monotonic, sleep
from unittest.mock import Mock

import pytest

from omo import authority, ownership_approval, wire
from omo.adapter.manifest import _validate_profile
from omo.hil.store import ControllerStore
from omo.manage import REPLY, REQUEST, Keeper
from omo.ownership_approval import fingerprint, require_approved
from omo.ros import serve
from tests.omo.deployment_fixture import ownership_document
from tests.omo.gateway_support import DEVICE, TOKEN, browser_socket, expect_close, session_socket
from tests.omo.test_board_gateway import open_pipe
from tests.omo.test_ownership_approval import ID, deploy


@pytest.fixture
def board(tmp_path, monkeypatch):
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
def page(board):
    url, _ = board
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


def test_refresh_on_the_same_ssh_grant_cannot_reuse_a_review(board, tmp_path):
    url, gateway = board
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


def test_revocation_during_archive_verification_prevents_saving(board, tmp_path, monkeypatch):
    url, _ = board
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


def test_native_bearer_connection_cannot_issue_or_confirm_browser_review(board, tmp_path):
    url, _ = board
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
