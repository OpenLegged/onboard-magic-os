"""The board's HIL agent: botlab-python's, plus byte pipes.

botlab-python's ``AgentState`` answers the HIL v2 protocol of a model-service
target and accepts extra operations. A board that runs whole controllers adds
one, ``pipe.open``: after it the connection is not the agent's any more. A
service on the device (OMO's simulation and management bus) speaks its own
protocol with the coordinator over the same bytes, and nothing here reads
them. The page finds the pipe by name in the ``hello`` reply.

The agent also keeps the whole shared release root: :class:`BoardAgent` opens
it with :class:`~omo.hil.store.ControllerStore`, and it refuses to remove a
controller release, because only OMO's service can tell whether one has a run
going.

``python -m omo.hil.agent`` is the resident agent entry point of a board with
pipes (``botlab-agent`` is botlab-python's and has none): ``connect`` dials a
gateway, ``serve`` listens, ``install`` puts ``connect`` under systemd.
"""
from __future__ import annotations

import argparse
import getpass
import os
import re
import select
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path

from botlab.hil.agent import AgentServer, AgentState, StreamEnded, serve_stream
from botlab.hil.protocol import (
    GATEWAY_LOOPBACK_HOSTS,
    LEASE_RELEASE_CLOSE_CODE,
    HilError,
    endpoint_address,
    gateway_endpoint,
    send,
)
from botlab.hil.service import check_env_token, install_service, uninstall_service, unit_hash

from .store import CONTROLLER, ControllerStore

#: How long either direction of a pipe waits before it looks at whether the
#: other end is still there, and how long dialing a pipe's service may take.
PIPE_SLICE = 0.5
PIPE_DIAL_TIMEOUT = 5.0
#: A device ID and a pipe name: letters, digits, ``_`` or ``-``, 1-64 of them.
_NAME = re.compile(r"[a-zA-Z0-9_-]{1,64}")
_CHUNK = 65536
#: Why :func:`serve_stream` ended, when a byte pipe did it: the text the
#: agent prints when it dials again because of it.
PIPE_ENDED = "a pipe closed on this device"


class BoardAgent(AgentState):
    """botlab-python's agent state with the board's byte pipes and release store.

    ``pipes`` maps a pipe name to what takes the connection over: a callable
    given the stream, in this process, or a loopback ``(host, port)``.
    """

    def __init__(self, models_dir: Path, backend, *, root: Path, pipes=None):
        # botlab-python's __init__ opens `root` with its own ProjectStore, which
        # does not know a controller manifest and would collect the archive of
        # every controller release as unreferenced. It gets a scratch root;
        # the shared one is opened below by the store that keeps both kinds.
        with tempfile.TemporaryDirectory(prefix="omo-agent-") as unused:
            super().__init__(models_dir, backend, root=Path(unused).resolve(),
                             operations={"pipe.open": self._open_pipe})
        #: A named pipe is a loopback address or a handler in this process.
        self.pipes = dict(pipes or {})
        self.store = ControllerStore(root)

    def device(self):
        return {**super().device(), "pipes": sorted(self.pipes)}

    def dispatch(self, owner, request):
        if isinstance(request, dict) and request.get("op") == "projects.remove":
            # Lock order everywhere is the agent's lock, then the store's. An
            # active session is botlab-python's refusal and keeps its message;
            # otherwise the store's transaction spans the check and the removal.
            with self.lock:
                if self.owner is None:
                    with self.store.transaction():
                        self._refuse_controller_removal(request)
                return super().dispatch(owner, request)
        return super().dispatch(owner, request)

    def _refuse_controller_removal(self, request):
        """A controller release may have a run going that only OMO's service sees."""
        project, build = request.get("project_id"), request.get("build_id")
        if build is None:
            releases = self.store.summary(project)["releases"]
            if any(item.get("execution_kind") == CONTROLLER for item in releases):
                raise HilError("Manage controller releases through OMO")
        elif self.store.manifest(project, build)["execution_kind"] == CONTROLLER:
            raise HilError("Manage controller releases through OMO")

    def _open_pipe(self, state, owner, request):
        """Hand this connection to a byte pipe. The pipe owns the stream it was
        opened on: when either end closes, the connection goes with it."""
        name = request.get("name")
        if not isinstance(name, str) or name not in self.pipes:
            known = ", ".join(sorted(self.pipes)) or "none"
            raise HilError(f"No pipe named {name!r} on this device; it offers: {known}")
        endpoint = self.pipes[name]
        if callable(endpoint):
            # After this acknowledgement the pipe owns the stream. In
            # particular, never send an agent error into the new protocol.
            send(owner, {"ok": True, "pipe": name})
            try:
                endpoint(owner)
            except Exception as error:
                raise StreamEnded(PIPE_ENDED) from error
            raise StreamEnded(PIPE_ENDED)
        host, port = endpoint
        try:
            peer = socket.create_connection((host, port), timeout=PIPE_DIAL_TIMEOUT)
        except OSError as error:
            raise HilError(f"Pipe {name!r} is not answering on {host}:{port}: {error}") from error
        # Send each frame as soon as it is read: a control loop's reply must
        # not wait for the acknowledgment of the one before it. The dial
        # timeout stays: a service that stops reading for that long ends the
        # pipe instead of holding its thread.
        peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        send(owner, {"ok": True, "pipe": name})
        carry(owner, peer)
        raise StreamEnded(PIPE_ENDED)


def carry(stream, peer) -> None:
    """Carry bytes between the coordinator's stream and a pipe's socket until
    one of them ends — and end both. Nothing is framed here: what is read
    goes out as it came, and the receiver sees the same bytes in the same
    order. The pipe's end closing ends the carry; the coordinator's stream
    failing raises what it raised, so its close code is still read."""
    gone, done = threading.Event(), threading.Event()

    def uplink():
        try:
            while not done.is_set():
                readable, _, _ = select.select([peer], [], [], PIPE_SLICE)
                if not readable:
                    continue
                chunk = peer.recv(_CHUNK)
                if not chunk:
                    break
                stream.sendall(chunk)
        except OSError:
            pass
        finally:
            gone.set()

    up = threading.Thread(target=uplink, daemon=True)
    up.start()
    try:
        stream.settimeout(PIPE_SLICE)
        while not gone.is_set():
            try:
                chunk = stream.recv(_CHUNK)
            except (TimeoutError, socket.timeout):
                continue
            if not chunk:
                break
            try:
                peer.sendall(chunk)
            except OSError:
                break
    finally:
        # Both directions look in slices: an end closing under the other's
        # read does not wake it everywhere (macOS leaves it asleep), so the
        # socket is closed only once its reader has left.
        try:
            peer.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        done.set()
        up.join(PIPE_DIAL_TIMEOUT)
        peer.close()


def parse_pipes(values) -> dict:
    """``NAME=HOST:PORT`` entries as ``{name: (host, port)}``.

    A pipe reaches a service on the device itself — loopback only, as the
    gateway binds — so a coordinator cannot use the agent to go anywhere the
    operator did not name."""
    pipes = {}
    for value in values or ():
        name, _, address = (value or "").partition("=")
        if not _NAME.fullmatch(name) or name in pipes:
            raise HilError("Pipe names may contain letters, digits, _ or - (1-64 chars), "
                           f"once each: {value!r}")
        try:
            host, port = endpoint_address(address)
        except HilError as exc:
            raise HilError(f"Pipe {name}: {exc}") from exc
        if host not in GATEWAY_LOOPBACK_HOSTS:
            raise HilError(f"Pipe {name}: {address} is not on this device; "
                           "a pipe reaches a loopback service (NAME=HOST:PORT)")
        pipes[name] = (host, port)
    return pipes


class _PipeOnlyBackend:
    """Minimal agent backend stub when standalone model-service inference is absent."""

    def describe(self) -> dict[str, object]:
        return {"backend": "omo"}

    def close(self) -> None:
        return None


def _agent(options, pipes) -> BoardAgent:
    root = options.root.expanduser()
    return BoardAgent(options.models_dir or root / "cache" / "models", _PipeOnlyBackend(),
                      root=root, pipes=pipes)


def _connect(options) -> int:
    """Resident outbound mode: dial the gateway and serve frames over WebSocket."""
    from botlab.hil import wsstream

    state = _agent(options, options.pipes)
    token = os.environ.get("BOTLAB_HIL_TOKEN") or getpass.getpass("Gateway token: ")
    print(f"BotLab HIL agent: dialing out to {options.gateway} as device {options.device}", flush=True)
    while True:
        released, ended = False, None
        try:
            stream = wsstream.connect_gateway(options.gateway, "agent", options.device, token)
        except HilError as exc:
            print(f"Gateway connection failed: {exc}", file=sys.stderr, flush=True)
            if options.retry_interval <= 0:
                return 1
        else:
            print(f"BotLab HIL agent: registered as {options.device} "
                  f"(pipes: {', '.join(sorted(state.pipes)) or 'none'})", flush=True)
            dropped = False
            try:
                ended = serve_stream(state, stream)
            except (OSError, EOFError, ValueError):
                dropped = True
            finally:
                state.disconnect(stream)
                released = stream.close_code == LEASE_RELEASE_CLOSE_CODE
                stream.close()
            if dropped:
                print("BotLab HIL agent: lease released by the coordinator" if released
                      else "BotLab HIL agent: gateway link dropped",
                      file=sys.stderr, flush=True)
            elif ended is not None:
                # The gateway is still there; only the service behind the
                # pipe went — the next coordinator should not wait out a
                # backoff for it.
                print(f"BotLab HIL agent: {ended}; dialing again", file=sys.stderr, flush=True)

        if options.retry_interval <= 0:
            return 0
        if not released and ended is None:
            time.sleep(options.retry_interval)


def _agent_unit(root: Path) -> str:
    return f"botlab-agent-{unit_hash(str(root))}.service"


def _report_install(summary: dict) -> None:
    print(f"Installed {summary['unit']}")
    print(f"  unit:  {summary['unit_file']}")
    print(f"  token: {summary['env_file']} (0600)")
    print(f"  starts at login; logs: journalctl --user -u {summary['unit']} -f")
    if summary["autostart"]:
        print("  autostart at boot: yes (lingering enabled)")
    else:
        print("  autostart at boot: no — a user service only starts at login.")
        print("  to start at boot without a login, run: "
              "sudo loginctl enable_linger $USER")


def _install(options) -> int:
    """Install the resident agent as a systemd user service.

    The unit runs ``connect`` under the installing interpreter with the token
    in a 0600 EnvironmentFile, so a reboot brings the agent back without a
    login (with lingering) or at first login (without).
    """
    gateway_endpoint(options.gateway)
    if not _NAME.fullmatch(options.device):
        raise HilError("Device ID may only contain letters, digits, _ or - (1-64 chars)")
    _pipes = parse_pipes(options.pipe)  # Refused before anything is written.
    token = check_env_token("BOTLAB_HIL_TOKEN",
                            os.environ.get("BOTLAB_HIL_TOKEN") or getpass.getpass("Gateway token: "))
    root = options.root.expanduser().absolute()
    if any(part.is_symlink() for part in (root, *root.parents)):
        raise HilError("BotLab storage root must not contain symlinks")
    root = root.resolve()
    summary = install_service(
        _agent_unit(root), f"OMO HIL gateway agent ({options.device})",
        [sys.executable, "-m", "omo.hil.agent", "connect",
         "--gateway", options.gateway, "--device", options.device,
         "--root", str(root), "--backend", options.backend,
         *[part for pipe in options.pipe for part in ("--pipe", pipe)]],
        root / "agent" / "gateway-token.env", {"BOTLAB_HIL_TOKEN": token},
        network_online=True, enable_linger=options.enable_linger)
    _report_install(summary)
    return 0 if summary["linger_error"] is None else 1


def _uninstall(options) -> int:
    root = options.root.expanduser().resolve()
    summary = uninstall_service(_agent_unit(root), root / "agent" / "gateway-token.env")
    print(f"Removed {summary['unit']} and {summary['env_file']}; "
          "deployed projects under the root are untouched.")
    return 0


def _add_pipe(parser):
    parser.add_argument("--pipe", action="append", default=[], metavar="NAME=HOST:PORT",
                        help="a byte pipe to a service on this device, by name, which the "
                             "coordinator opens with pipe.open (repeatable)")


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["connect"]:
        parser = argparse.ArgumentParser(
            prog="python -m omo.hil.agent connect",
            description="Dial out to a BotLab HIL gateway and serve the device")
        parser.add_argument("--gateway", required=True, help="ws:// gateway origin (loopback only)")
        parser.add_argument("--device", required=True, help="device ID to register as")
        parser.add_argument("--root", type=Path, default=Path("~/botlab"), help="Agent and project storage root")
        parser.add_argument("--models-dir", type=Path, help="Legacy model cache (default: ROOT/cache/models)")
        parser.add_argument("--backend", default="onnxruntime", help="onnxruntime or module:factory")
        parser.add_argument("--inference-timeout", type=float, default=3.0,
                            help="Backend inference deadline in seconds")
        parser.add_argument("--retry-interval", type=float, default=5.0,
                            help="seconds between gateway reconnection attempts; a normal "
                                 "coordinator release redials immediately; 0 exits on loss")
        _add_pipe(parser)
        options = parser.parse_args(argv[1:])
        try:
            options.gateway = gateway_endpoint(options.gateway)
            options.pipes = parse_pipes(options.pipe)
        except HilError as exc:
            print(f"omo.hil.agent connect: {exc}", file=sys.stderr)
            return 1
        return _connect(options)
    if argv[:1] in (["install"], ["uninstall"]):
        install = argv[0] == "install"
        parser = argparse.ArgumentParser(
            prog=f"python -m omo.hil.agent {argv[0]}",
            description=("Install" if install else "Remove")
                      + " the resident gateway agent as a systemd user service")
        if install:
            parser.add_argument("--gateway", required=True, help="ws:// gateway origin (loopback only)")
            parser.add_argument("--device", required=True, help="device ID to register as")
            parser.add_argument("--backend", default="onnxruntime", help="onnxruntime or module:factory")
            parser.add_argument("--enable-linger", action="store_true",
                                help="also enable user lingering so the service starts at "
                                     "boot without a login (may need sudo)")
            _add_pipe(parser)
        parser.add_argument("--root", type=Path, default=Path("~/botlab"),
                            help="Agent and project storage root (keys the unit name)")
        options = parser.parse_args(argv[1:])
        try:
            return (_install if install else _uninstall)(options)
        except HilError as exc:
            print(f"omo.hil.agent {argv[0]}: {exc}", file=sys.stderr)
            return 1
    if argv[:1] == ["serve"]:
        argv.pop(0)
    parser = argparse.ArgumentParser(
        prog="python -m omo.hil.agent [serve]",
        description="Serve a BotLab HIL target with byte pipes on a trusted network")
    parser.add_argument("--host", required=True, help="Explicit development-interface address")
    parser.add_argument("--port", type=int, default=50051)
    parser.add_argument("--root", type=Path, default=Path("~/botlab"), help="Agent and project storage root")
    parser.add_argument("--models-dir", type=Path, help="Legacy model cache (default: ROOT/cache/models)")
    parser.add_argument("--backend", default="onnxruntime", help="onnxruntime or module:factory")
    parser.add_argument("--inference-timeout", type=float, default=3.0,
                        help="Backend inference deadline in seconds")
    _add_pipe(parser)
    options = parser.parse_args(argv)
    try:
        pipes = parse_pipes(options.pipe)
    except HilError as exc:
        print(f"omo.hil.agent serve: {exc}", file=sys.stderr)
        return 1
    state = _agent(options, pipes)
    with AgentServer((options.host, options.port), state) as server:
        print(f"BotLab HIL agent: {options.host}:{server.server_address[1]} ({options.backend})", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            with state.lock:
                state._release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
