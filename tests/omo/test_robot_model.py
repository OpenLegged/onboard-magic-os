"""The model shown to a paired observer comes from its selected deployment."""

import base64
import hashlib
import io
import json
import sys
import tarfile
import threading
from unittest.mock import Mock

import pytest

from omo import manage
from omo._errors import OmoError
from omo.real import model, monitor
from omo.wire import omob
from tests.omo.deployment_fixture import deployment_files
from tests.omo.gateway_support import Client, browser_socket, open_pipe
from tests.omo.support import _profile
from tests.omo.test_archive_index import deploy as deploy_split
from tests.omo.test_authority_lifecycle import deploy
from tests.omo.test_board_ownership import board as board
from tests.omo.test_board_ownership import token_file as token_file
from tests.omo.test_live import STREAM
from tests.omo.test_live import local as local
from tests.omo.test_manage import ARM, PROJECT, an_archive, deploy_as_the_page

ENTRY = "assets/robot.xml"


def observed(local, monkeypatch):
    page, _ = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    args = deploy(page, _profile().document, approve=True)
    args.pop("seconds")
    args["stream"] = STREAM
    assert page.ask("robot.observe", **args)["robot_model"] == 1
    page.hear("robot.sample")
    return page, args


@pytest.fixture
def encrypted(board, monkeypatch):
    # Real direct pairing, OMOB and deployment store. Keep the observer alive
    # without hardware, and keep its sample frames out of this request reader.
    monkeypatch.setattr(monitor, "command", lambda *_: [sys.executable, "-c", "import sys; sys.stdin.buffer.read()"])
    with browser_socket(board.direct) as raw:
        peer = Client(raw)
        open_pipe(peer)
        codec = omob.OmobLink(omob.load())
        number = 0

        def ask(op, **args):
            nonlocal number
            number += 1
            peer.send(codec.encode(manage.REQUEST, json.dumps(dict(op=op, id=number, **args)))[0])
            arrived = []
            codec.receive(peer.recv(), arrived)
            [(topic, text, _)] = arrived
            reply = json.loads(text)
            assert topic == manage.REPLY and reply["id"] == number
            return reply

        yield ask


def test_deployed_mjcf_closure_over_the_wire(encrypted, monkeypatch):
    image = pytest.importorskip("PIL.Image")
    ask = encrypted
    files = dict(deployment_files(_profile().document, ARM))
    files["controller.py"] = b"raise AssertionError('never run the project')"
    files["policy.onnx"] = files["assets/unrelated.stl"] = b"unrelated"
    files[ENTRY] = files[ENTRY].replace(b"<mujoco>", b'''<mujoco>
        <compiler meshdir="parts" texturedir="images"/>
        <include file="parts/visual.xml"/>''')
    files["assets/parts/visual.xml"] = b'''<mujocoinclude><asset>
        <mesh name="part" file="part.obj"/>
        <texture name="surface" type="2d" file="surface.png"/>
        </asset></mujocoinclude>'''
    files["assets/parts/part.obj"] = b"# comment\n" * (model.CHUNK // 10) + (
        b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 4 2 3\n")
    picture = io.BytesIO()
    image.new("RGB", (8, 8), (1, 2, 3)).save(picture, format="PNG")
    files["assets/images/surface.png"] = picture.getvalue()
    ref = deploy_as_the_page(ask, list(files.items()))
    args = dict(project_id=PROJECT["id"], build_id=ref["current_build_id"], stream=STREAM)
    build = Mock(wraps=model.index)
    monkeypatch.setattr(model, "index", build)
    assert ask("robot.observe", **args)["robot_model"] == 1
    build.assert_not_called()
    assert not ask("robot.model.read", index=0, offset=0, **args)["ok"]
    reply = ask("robot.model", **args)
    assert reply["ok"], reply
    assert reply["entry"] == ENTRY and reply["chunk"] == model.CHUNK
    assert ask("robot.model", **args)["files"] == reply["files"]
    build.assert_called_once()
    assert {item["path"] for item in reply["files"]} == {
        ENTRY, "assets/parts/visual.xml", "assets/parts/part.obj", "assets/images/surface.png",
    }
    for i, item in enumerate(reply["files"]):
        data = bytearray()
        while len(data) < item["size"]:
            assert ask("robot.alive", stream=STREAM)["ok"]
            chunk = ask("robot.model.read", index=i, offset=len(data), **args)
            assert chunk["index"] == i and chunk["offset"] == len(data)
            payload = base64.b64decode(chunk["data"], validate=True)
            assert len(payload) == min(model.CHUNK, item["size"] - len(data))
            data.extend(payload)
        assert data == files[item["path"]]
        assert hashlib.sha256(data).hexdigest() == item["sha256"]
    source = build.call_args[0][0]
    assert ask("robot.close", stream=STREAM)["ok"]
    assert source.closed
    assert not ask("robot.model.read", index=0, offset=0, **args)["ok"]


@pytest.mark.parametrize("split_entry", [False, True])
def test_split_model_and_assets_use_the_observed_build(local, monkeypatch, split_entry):
    page, _ = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    files = dict(deployment_files(_profile().document, ARM))
    files[ENTRY] = files[ENTRY].replace(b"<mujoco>", b'<mujoco><include file="visual.xml"/>')
    files["assets/visual.xml"] = b'<mujocoinclude><asset><mesh file="part.obj"/></asset></mujocoinclude>'
    files["assets/part.obj"] = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 4 2 3\n"
    expected = {name: data for name, data in files.items() if name.startswith("assets/")}
    split = [ENTRY if split_entry else "assets/visual.xml", "assets/part.obj"]
    assets = [(name, files.pop(name)) for name in split] + [("assets/unrelated.onnx", b"unused")]
    project, build = deploy_split(page.keeper, list(files.items()), assets=assets)
    args = dict(project_id=project, build_id=build, stream=STREAM)
    assert page.ask("robot.observe", **args)["robot_model"] == 1
    reply = page.ask("robot.model", **args)
    assert reply["ok"], reply
    assert reply["entry"] == ENTRY and {item["path"] for item in reply["files"]} == expected.keys()
    for i, item in enumerate(reply["files"]):
        data = expected[item["path"]]
        chunk = page.ask("robot.model.read", index=i, offset=1, **args)
        assert base64.b64decode(chunk["data"], validate=True) == data[1:]
        assert item["size"] == len(data) and item["sha256"] == hashlib.sha256(data).hexdigest()
    # A split blob that changes after inventory must not be read by name alone.
    index = next(i for i, item in enumerate(reply["files"]) if item["path"] == "assets/part.obj")
    digest = reply["files"][index]["sha256"]
    blob = page.keeper._store.object_path(digest)
    blob.unlink()
    blob.write_bytes(b"!" * len(expected["assets/part.obj"]))
    assert not page.ask("robot.model.read", index=index, offset=0, **args)["ok"]


def test_only_the_active_paired_observer_can_read_the_model(local, monkeypatch):
    page, args = observed(local, monkeypatch)
    assert page.ask("robot.model", **args)["ok"]
    read = dict(args, index=0, offset=0)
    for bad in (dict(stream="another-observation"), dict(project_id="other"), dict(build_id="0" * 64),
                dict(path="controller.py"), dict(index=True), dict(index=-1), dict(index=1),
                dict(offset=True), dict(offset=-1), dict(offset=model.CHUNK)):
        assert not page.ask("robot.model.read", **{**read, **bad})["ok"]
    with monkeypatch.context() as patch:
        patch.setattr(page.bus, "paired_browser", lambda connection: False)
        assert not page.ask("robot.model", **args)["ok"]
        assert not page.ask("robot.model.read", **read)["ok"]
    assert page.ask("start", mode="real", device="demo", confirm_motion=True, **args)["ok"]
    assert not page.ask("robot.model", **args)["ok"]
    assert not page.ask("robot.model.read", **read)["ok"]
    assert page.ask("stop")["ok"]


def test_index_does_not_block_heartbeat_close_or_reselection(local, monkeypatch):
    page, args = observed(local, monkeypatch)
    entered, release = threading.Event(), threading.Event()
    original = model.index
    opened = []

    def block(source, asset, **kwargs):
        opened.append(source)
        entered.set()
        assert release.wait(8)
        return original(source, asset, **kwargs)

    monkeypatch.setattr(model, "index", block)
    pulse = Mock(wraps=monitor.heartbeat)
    monkeypatch.setattr(monitor, "heartbeat", pulse)
    page.page.publish(manage.REQUEST, json.dumps(dict(op="robot.model", id=500, **args)))
    try:
        assert entered.wait(3)
        assert page.ask("robot.alive", stream=STREAM, wait=2)["ok"]
        pulse.assert_called_once_with(page.keeper._monitor.process)
        assert page.ask("robot.close", stream=STREAM, wait=2)["ok"]
        args["stream"] = "replacement-stream"
        page.page.publish(manage.REQUEST, json.dumps(dict(op="robot.observe", id=501, **args)))
        assert page.ask("robot.alive", stream=args["stream"], wait=2)["ok"]
    finally:
        release.set()
    assert page.ask("status")["ok"]
    assert [(r["id"], r["ok"]) for r in page.replies] == [(500, False), (501, True)]
    assert opened[0].closed and page.keeper._model is None
    assert page.ask("robot.model", **args)["ok"]


def manifest(xml, *files):
    source = io.BytesIO(manage.pack_archive([(ENTRY, xml), *files]))
    return model.index(source, {"path": ENTRY, "sha256": hashlib.sha256(xml).hexdigest()})


@pytest.mark.parametrize("ref", ["../controller.py", "policy.onnx", "../../outside.stl",
                                  "/etc/secret.stl", "missing.stl", "foo:bar.stl"])
def test_non_model_files_and_unsafe_dependencies_are_rejected(ref):
    xml = f'<mujoco><asset><mesh file="{ref}"/></asset></mujoco>'.encode()
    with pytest.raises(OmoError):
        manifest(xml, ("controller.py", b"code"), ("assets/policy.onnx", b"weights"),
                 ("assets/foo:bar.stl", b"unsupported"))


def test_model_bounds_and_xml_checks(monkeypatch):
    xml = b'<mujoco><asset><mesh file="part.stl"/></asset></mujoco>'
    mesh = ("assets/part.stl", b"some bytes")
    with pytest.raises(OmoError):
        manifest(b'<!DOCTYPE mujoco><mujoco/>')
    with pytest.raises(OmoError):
        manifest(xml, (mesh[0], b""))
    link = tarfile.TarInfo(ENTRY)
    link.type = tarfile.SYMTYPE
    link.linkname = "outside.xml"
    with pytest.raises(OmoError):
        model.index(io.BytesIO(an_archive(link)), {"path": ENTRY, "sha256": ""})
    for name, limit in [("MAX_BYTES", len(xml)), ("MAX_FILES", 1), ("MAX_XML_BYTES", 1)]:
        with monkeypatch.context() as patch, pytest.raises(OmoError):
            patch.setattr(model, name, limit)
            manifest(xml, mesh)


def test_deployed_local_urdf_uses_only_the_robot_asset_files():
    path = "assets/arm.urdf"
    xml = b"""<robot name="arm"><link name="base"><visual><geometry>
        <mesh filename="part.obj"/></geometry></visual></link></robot>"""
    source = io.BytesIO(manage.pack_archive([(path, xml), ("assets/part.obj", b"# OBJ"), ("assets/other.obj", b"#")]))
    robot = model.index(source, {"path": path, "sha256": hashlib.sha256(xml).hexdigest()})
    assert {entry["path"] for entry in robot.files} == {path, "assets/part.obj"}


def test_archive_modified_after_observation_is_not_downloadable(local, monkeypatch):
    page, args = observed(local, monkeypatch)
    store = page.keeper._store
    entry, = store.manifest(args["project_id"], args["build_id"])["resources"]
    path = store.object_path(entry["sha256"])
    content = path.read_bytes()
    path.write_bytes(content.replace(b"<mujoco>", b"<edited>"))
    reply = page.ask("robot.model", **args)
    assert not reply["ok"] and "SHA-256" in reply["error"]
    assert page.keeper._model is None
    assert page.ask("robot.alive", stream=STREAM)["ok"]
