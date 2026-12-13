"""Run a deployed controller twice through the paired, local omo serve gateway."""

import json
import os
import queue
import sys
import threading
from collections import defaultdict, deque
from contextlib import closing
from dataclasses import replace
from itertools import count
from pathlib import Path

import pytest
import yaml

from botlab.hil.wsstream import WebSocketStream
from omo import AuthorityError, authority, transport, wire
from omo.adapter.manifest import project_ownership
from omo.bus import COMMAND, INFO, RECEIPT, RESET, STATE
from omo.contract import ACTIVE, CONTROL, STOP, Receipt
from omo.manage import EVENT, REPLY, REQUEST
from omo.ownership_approval import fingerprint, review
from omo.ros import serve
from tests.omo.conftest import ARM_CONTROLLER, complete_document, write_arm_project
from tests.omo.test_board_gateway import open_pipe
from tests.omo.test_manage import deploy_as_the_page
from tests.omo.test_web_sim import BROWSER, INITIAL
from tests.omo.test_wire import spin_until
from tests.test_hil_gateway import DEVICE, TOKEN, browser_socket, session_socket


@pytest.fixture
def page(tmp_path, monkeypatch):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    # The controller starts in its own working directory.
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
    try:
        with session_socket(url), browser_socket(url) as ws, closing(wire.WireBus()) as bus:
            open_pipe(ws)
            bus.attach(WebSocketStream(ws))
            yield bus
    finally:
        server.shutdown()
        service.join(timeout=10)
        assert not service.is_alive()


@pytest.mark.parametrize("handoff", [False, pytest.param(True, marks=pytest.mark.skipif(
    os.name != "posix", reason="board ownership requires a POSIX lock"))])
def test_local_hil_stop_while_paused_and_restart(tmp_path, page, monkeypatch, handoff):
    messages = defaultdict(deque)
    for topic in (RESET, COMMAND, REPLY, EVENT):
        page.subscribe(topic, messages[topic].append)
    ids = count(1)

    def take(topic):
        spin_until(page, lambda: messages[topic] or (topic in (RESET, COMMAND) and messages[EVENT]))
        assert messages[topic], messages[EVENT]
        return messages[topic].popleft()

    def request(op, **params):
        number = next(ids)
        page.publish(REQUEST, json.dumps(dict(id=number, op=op, **params)))
        return number

    def answer(number):
        reply = json.loads(take(REPLY))
        assert reply["id"] == number and reply["ok"], reply
        return reply

    def ask(op, **params):
        return answer(request(op, **params))

    def reset(generation):
        info = replace(BROWSER, dimensions={"nq": 2, "nv": 2, "nu": 2})
        state = replace(INITIAL, generation=generation, qpos=(0.0, 0.0), qvel=(0.0, 0.0))
        page.publish(INFO, transport.encode_info(info))
        page.publish(STATE, transport.encode_state(state))
        return state

    def acknowledge(state, kind, sequence):
        frame = transport.decode_frame(take(COMMAND))
        assert (frame.generation, frame.kind, frame.sequence) == (state.generation, kind, sequence)
        if state.session is not None:
            assert frame.session == state.session
        if kind == CONTROL:
            assert frame.output == {"ctrl": [1.5, -2.0]}
        receipt = Receipt(True, sequence, None, state.stamp, frame.target_id, frame.generation, frame.session, kind)
        page.publish(RECEIPT, transport.encode_receipt(receipt))
        return frame.session

    folder = write_arm_project(tmp_path / "arm", controller=ARM_CONTROLLER.replace("target=", "control="),
                               target=(1.5, -2.0))
    files = [(f.name, f.read_bytes()) for f in sorted(folder.iterdir())]
    if handoff:
        # Run the real subprocess runner with an isolated file as the only
        # controller. No system services, device commands or ROS are involved.
        monkeypatch.setenv("HOME", str(tmp_path))
        marker = tmp_path / "controller.active"
        marker.touch()
        prefix = [sys.executable, "-I", "-c"]
        writer = {"id": "external",
                  "active_if": [*prefix, "import os,sys; sys.exit(0 if os.path.exists(sys.argv[1]) else 3)", str(marker)],
                  "stop": [*prefix, "import os,sys; os.unlink(sys.argv[1]); open(sys.argv[1]+'.log','a').write('-')",
                           str(marker)],
                  "start": [*prefix, "import sys; open(sys.argv[1],'w'); open(sys.argv[1]+'.log','a').write('+')",
                            str(marker)]}
        ownership = complete_document()["ownership"]
        ownership["vendor_writers"] = [writer]
        ownership["acquire"]["probe"] = [*prefix, "import os,sys; print(int(os.path.exists(sys.argv[1])))", str(marker)]
        config = tmp_path / "sim2real.yaml"
        config.write_text(yaml.safe_dump({"ownership": ownership}))
        files.append(("config/sim2real.yaml", config.read_bytes()))
    project = deploy_as_the_page(ask, files)
    if handoff:
        assert marker.exists()
        digest = fingerprint(project["id"], project_ownership(config))
        review(tmp_path / "store", project["id"], approve=digest, revoke=False)
        assert marker.exists()
    state = reset(1)
    sessions = set()
    for run_id in (1, 2):
        run = ask("start", project_id=project["id"], build_id=project["current_build_id"])["run"]
        assert (run["id"], run["state"], run["mode"]) == (run_id, "running", "simulation")
        generation, _ = transport.decode_web_reset(take(RESET))
        assert generation == state.generation
        state = reset(generation + 1)

        # Apply the first control. Hold the second at the same physics boundary.
        session = acknowledge(state, CONTROL, 1)
        assert session and session not in sessions
        sessions.add(session)
        state = replace(state, status=ACTIVE, session=session, sequence=1, stamp=0.02)
        page.publish(STATE, transport.encode_state(state))
        acknowledge(state, CONTROL, 2)
        page.publish(STATE, transport.encode_state(replace(state, paused=True)))
        assert ask("status")["simulation"]["ready"]
        if handoff:
            assert not marker.exists()

        # Reset while paused. The old step never advances. A new policy
        # session starts at the first control of the next scene generation.
        selection = dict(project_id=run["project"], build_id=run["build_id"])
        for stale in ({"run_id": run_id + 1}, {"build_id": "0" * 64}):
            request("reset", **(selection | {"run_id": run_id} | stale))
            assert not json.loads(take(REPLY))["ok"]
        pending = request("reset", run_id=run_id, **selection)
        assert transport.decode_web_reset(take(RESET))[0] == state.generation
        assert not messages[REPLY]
        state = reset(state.generation + 1)
        assert answer(pending)["run_id"] == run_id
        session = acknowledge(state, CONTROL, 1)
        assert session and session not in sessions
        sessions.add(session)
        state = replace(state, status=ACTIVE, session=session, paused=True)
        page.publish(STATE, transport.encode_state(state))
        assert ask("status")["run"] == run
        assert not messages[EVENT]
        if handoff:
            assert not marker.exists()
            assert marker.with_suffix(".active.log").read_text() == "-+" * (run_id - 1) + "-"
            with pytest.raises(AuthorityError):
                authority.device_lock()

        stop = request("stop")
        acknowledge(state, STOP, 1)
        ended = answer(stop)["run"]
        assert (ended["id"], ended["ended"], ended["by"]) == (run_id, "stopped", "page"), ended
        assert ended["stop_confirmed"]
        if handoff:
            assert marker.exists()
            assert json.loads(take(EVENT)) == {"event": "run.restoring", "run": {**run, "restoring": True}}
            assert marker.with_suffix(".active.log").read_text() == "-+" * run_id
            assert ended["ownership"] == {"stopped": ["external"], "restored": ["external"], "failed": []}
        assert json.loads(take(EVENT)) == {"event": "run.ended", "run": ended}
        if os.name == "posix":
            with pytest.raises(ProcessLookupError):
                os.kill(run["pid"], 0)
