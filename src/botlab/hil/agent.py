"""Generic target agent for a trusted, isolated development network.

This MVP transport has no network authentication or encryption. Bind to the
explicit development interface; do not expose the agent to untrusted networks.
"""
from __future__ import annotations

import argparse
import base64
import getpass
import hashlib
import os
import platform
import re
import select
import socket
import socketserver
import sys
import tempfile
import threading
import time
import uuid
from pathlib import Path

from .artifacts import MODEL_KINDS, UPLOAD_OPS, ProjectStore, dispatch_upload, resources_of
from .protocol import (
    GATEWAY_LOOPBACK_HOSTS,
    LEASE_RELEASE_CLOSE_CODE,
    MAX_CHUNK_BYTES,
    MAX_MODEL_BYTES,
    SHA256,
    VERSION,
    HilError,
    Message,
    decode_tensors,
    endpoint_address,
    gateway_endpoint,
    pack_tensors,
    ports,
    receive,
    send,
    tensors,
)

#: How long either direction of a pipe waits before it looks at whether the
#: other end is still there.
_PIPE_SLICE = 0.5
_PIPE_DIAL_TIMEOUT = 5.0
#: A device ID and a pipe name: letters, digits, ``_`` or ``-``, 1-64 of them.
_NAME = re.compile(r"[a-zA-Z0-9_-]{1,64}")
_CHUNK = 65536

#: Why :func:`serve_stream` ended, when a byte pipe did it.
PIPE_ENDED = "pipe ended"


class PipeEnded(Exception):
    """A byte pipe closed on this device's side. The connection goes with it."""


class InferReply(dict):
    """Inference reply header with its ordered binary tensor sections attached."""

    def __init__(self, header: dict, sections: list[bytes]):
        super().__init__(header)
        self.sections = sections


class AgentState:
    def __init__(self, models_dir: Path, backend, *, root: Path | None = None, pipes=None):
        self.models_dir = Path(models_dir).expanduser().resolve()
        self.models_dir.mkdir(parents=True, exist_ok=True)
        self.backend = backend
        self.lock = threading.RLock()
        self.owner = None
        self.session = None
        self.sequence = -1
        self.models = {}
        self.calls = 0
        self.store = ProjectStore(root if root is not None else self.models_dir.parent / "botlab")
        self.loaded = None
        self.project_owner = None
        #: A named pipe is a loopback address or a handler in this process.
        self.pipes = dict(pipes or {})

    def device(self):
        return {"hostname": platform.node(), "machine": platform.machine(),
                "protocol": VERSION, "calls": self.calls, **self.backend.describe(),
                "capabilities": {"projects": 1, "deploymentVersions": 1, "stagedDeploy": 1},
                "pipes": sorted(self.pipes),
                "loaded": self.loaded,
                "state": "running" if self.session else "loaded" if self.loaded else "idle"}

    def _release(self):
        session = self.session
        models, self.models = self.models, {}
        self.owner = self.session = None
        self.sequence = -1
        if session and self.loaded:
            try:
                self.store.log(self.loaded["project_id"], session, "stopped", calls=self.calls)
            except OSError:
                pass  # Disk-full logs must never prevent releasing the runtime.
        if callable(getattr(self.backend, "reset", None)):
            self.backend.reset()
            return
        for handle, _, _ in models.values():
            try:
                self.backend.close(handle)
            except Exception:
                pass

    def disconnect(self, owner):
        with self.lock:
            if self.owner is owner:
                self._release()
            if self.project_owner is owner:
                self.loaded = self.project_owner = None
            self.store.cancel_stagings(owner)

    def dispatch(self, owner, request):
        if request.get("op") == "infer":
            return self._infer(owner, request)
        if isinstance(request, Message) and len(request.binary) > 0:
            raise HilError("Unexpected binary payload for non-infer operation")
        if request.get("op") == "pipe.open":
            return self._open_pipe(owner, request)
        with self.lock:
            op = request.get("op")
            if op == "hello":
                return {"device": self.device()}
            if op == "projects.list":
                projects = self.store.list()
                for project in projects:
                    if self.loaded and project["id"] == self.loaded["project_id"]:
                        project["state"] = "running" if self.session else "loaded"
                return {"projects": projects, "loaded": self.loaded}
            if op == "blob.get":
                return self._blob_get(request)
            if isinstance(op, str) and op.startswith(("projects.", "blob.")):
                return self._project_operation(owner, request)
            if op == "start":
                if self.owner is not None:
                    raise HilError("Target already has an active session; stop it before starting another")
                if self.project_owner is not None and self.project_owner is not owner:
                    raise HilError("Target project is loaded by another connection")
                self.owner, self.session = owner, uuid.uuid4().hex
                self.sequence = -1
                if self.loaded:
                    self.store.log(self.loaded["project_id"], self.session, "started",
                                   build_id=self.loaded["build_id"])
                return {"session": self.session, "device": self.device()}
            if self.owner is not owner or not self.session or request.get("session") != self.session:
                raise HilError("Stale or inactive HIL session")
            if op == "stop":
                self._release()
                return {"stopped": True}
            if op == "load":
                return self._load(request)
            raise HilError("Unknown HIL operation")

    def _project_operation(self, owner, request):
        if self.owner is not None:
            raise HilError("Stop the active session before managing target projects")
        op = request["op"]
        # Independent inventory connections may clean up unused deployments.
        # Only removal gets this exception; selection and execution keep their
        # existing ownership lease. The loaded release is protected below.
        if self.project_owner is not None and self.project_owner is not owner and op != "projects.remove":
            raise HilError("Target project is loaded by another connection")
        if op in ("projects.deploy", "projects.stage"):
            backend = self.backend.describe().get("backend")
            envelope = request.get("artifact") if op == "projects.deploy" else request
            manifest = envelope.get("manifest") if isinstance(envelope, dict) else None
            if (not isinstance(manifest, dict) or manifest.get("backend") != backend
                    or manifest.get("execution_kind") != "model-service"):
                raise HilError(f"Deployment backend does not match target backend {backend}")
            if op == "projects.deploy":
                return self.store.deploy(envelope)
        if op in UPLOAD_OPS:
            return dispatch_upload(self.store, owner, request)
        if op == "projects.load":
            with self.store.transaction():
                manifest = self.store.manifest(request.get("project_id"), request.get("build_id"))
                if (manifest["execution_kind"] != "model-service"
                        or manifest["backend"] != self.backend.describe().get("backend")):
                    raise HilError("Deployment backend does not match target backend")
                selection = {"project_id": manifest["project"]["id"], "build_id": manifest["build_id"],
                             "name": manifest["project"]["name"], "resources": resources_of(manifest),
                             "project_digest": manifest["project_digest"]}
                self.store.select(selection["project_id"], selection["build_id"])
            self.loaded, self.project_owner = selection, owner
            return {"loaded": self.loaded}
        if op == "projects.unload":
            self.loaded = self.project_owner = None
            return {"loaded": None}
        if op == "projects.remove":
            project_id, build_id = request.get("project_id"), request.get("build_id")
            if self.loaded and self.loaded["project_id"] == project_id and (
                build_id is None or self.loaded["build_id"] == build_id
            ):
                raise HilError("Unload the project before deleting its loaded release")
            # A shared root may contain OMO releases with a live run. Only
            # the OMO service can check that run's lifetime before removal.
            with self.store.transaction():
                if build_id is None:
                    if any(item.get("execution_kind") == "controller"
                           for item in self.store.summary(project_id)["releases"]):
                        raise HilError("Manage controller releases through OMO")
                elif self.store.manifest(project_id, build_id)["execution_kind"] == "controller":
                    raise HilError("Manage controller releases through OMO")
                return self.store.remove(project_id, build_id)
        raise HilError("Unknown project operation")

    def _infer(self, owner, request):
        with self.lock:
            if self.owner is not owner or not self.session or request.get("session") != self.session:
                raise HilError("Stale or inactive HIL session")
            seq = request.get("seq")
            if type(seq) is not int or seq < 0 or seq <= self.sequence:
                raise HilError("Inference sequence must increase within a session")
            model = request.get("model")
            if model not in self.models:
                raise HilError("Model is not loaded in this session")
            handle, inputs, outputs = self.models[model]
            raw = request.binary if isinstance(request, Message) else memoryview(b"")
            feed = decode_tensors(request.get("inputs"), raw, inputs)
            self.sequence = seq
            session = self.session
        # Native backend execution must never hold the management lock. The CLI
        # backend is a killable process with a bounded inference deadline.
        started = time.perf_counter()
        result = self.backend.infer(handle, feed)
        elapsed = (time.perf_counter() - started) * 1000
        with self.lock:
            if self.session != session or self.owner is not owner:
                raise HilError("Inference finished after its session was stopped")
            result = tensors(result, outputs)
            descriptors, sections = pack_tensors(result, outputs)
            self.calls += 1
            return InferReply({"session": session, "seq": seq, "outputs": descriptors,
                               "inference_ms": elapsed, "calls": self.calls}, sections)

    def _open_pipe(self, stream, request):
        """Hand this connection to a byte pipe: a service on this device that
        speaks its own protocol with the coordinator. The gateway relays
        frames unopened, and so does the pipe — nothing here reads them. The
        pipe owns the connection it was opened on: when either end closes,
        the connection ends with it (:class:`PipeEnded`)."""
        name = request.get("name")
        if not isinstance(name, str) or name not in self.pipes:
            known = ", ".join(sorted(self.pipes)) or "none"
            raise HilError(f"No pipe named {name!r} on this device; it offers: {known}")
        endpoint = self.pipes[name]
        if callable(endpoint):
            # After this acknowledgement the pipe owns the stream. In
            # particular, never send an agent error into the new protocol.
            send(stream, {"ok": True, "pipe": name})
            try:
                endpoint(stream)
            except Exception as error:
                raise PipeEnded(name) from error
            raise PipeEnded(name)
        host, port = endpoint
        try:
            peer = socket.create_connection((host, port), timeout=_PIPE_DIAL_TIMEOUT)
        except OSError as error:
            raise HilError(f"Pipe {name!r} is not answering on {host}:{port}: {error}") from error
        # Send each frame as soon as it is read: a control loop's reply must
        # not wait for the acknowledgment of the one before it. The dial
        # timeout stays: a service that stops reading for that long ends the
        # pipe instead of holding its thread.
        peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        send(stream, {"ok": True, "pipe": name})
        carry(stream, peer)
        raise PipeEnded(name)

    def _blob_get(self, request):
        digest, offset, length = request.get("sha256"), request.get("offset", 0), request.get("length")
        if type(length) is int and length > MAX_CHUNK_BYTES:
            raise HilError(f"Blob reads are capped at {MAX_CHUNK_BYTES} bytes per request")
        result = self.store.read_blob(digest, offset, length)
        return {"sha256": digest, "total": result["total"], "offset": offset,
                "data": base64.b64encode(result["data"]).decode("ascii")}

    def _load(self, request):
        digest, encoded = request.get("sha256"), request.get("data")
        if not isinstance(digest, str) or not SHA256.fullmatch(digest):
            raise HilError("Model identity must be a SHA-256 digest")
        if digest in self.models:
            _, inputs, outputs = self.models[digest]
            return {"sha256": digest, "inputs": inputs, "outputs": outputs}
        if len(self.models) >= 32:
            raise HilError("A session may load at most 32 models")
        if self.loaded:
            entry = next((item for item in self.loaded["resources"]
                          if item["sha256"] == digest and item["kind"] in MODEL_KINDS), None)
            if entry is None:
                raise HilError("Model is not part of the loaded deployment; build and deploy this project again")
            with self.store.transaction():
                self.store.manifest(self.loaded["project_id"], self.loaded["build_id"], verify_files=True)
                release = self.store.release_path(self.loaded["project_id"], self.loaded["build_id"])
                return self._load_path(digest, self.store.blob_path(entry, release))
        if not isinstance(encoded, str) or len(encoded) > ((MAX_MODEL_BYTES + 2) // 3) * 4:
            raise HilError("Model exceeds the 32 MiB limit")
        try:
            content = base64.b64decode(encoded, validate=True)
        except ValueError as exc:
            raise HilError("Invalid model base64") from exc
        if not content or len(content) > MAX_MODEL_BYTES or hashlib.sha256(content).hexdigest() != digest:
            raise HilError("Model SHA-256 verification failed")
        path = self.models_dir / (digest + ".onnx")
        if path.is_symlink():
            raise HilError("Model cache path must not be a symlink")
        if not path.exists() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            usage = sum(p.stat().st_size for p in self.models_dir.glob("*.onnx") if not p.is_symlink())
            if usage + len(content) > 256 * 1024 * 1024:
                raise HilError("Model cache exceeds 256 MiB; remove unused models on the target")
            fd, temporary = tempfile.mkstemp(dir=self.models_dir, prefix=".upload-")
            try:
                with os.fdopen(fd, "wb") as stream:
                    stream.write(content)
                os.replace(temporary, path)
            finally:
                Path(temporary).unlink(missing_ok=True)
        return self._load_path(digest, path)

    def _load_path(self, digest, path):
        handle, inputs, outputs = self.backend.load(path)
        try:
            ports(inputs)
            ports(outputs)
        except HilError:
            self.backend.close(handle)
            raise
        self.models[digest] = (handle, inputs, outputs)
        return {"sha256": digest, "inputs": inputs, "outputs": outputs}


class AgentServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address, state: AgentState):
        self.state = state
        super().__init__(address, AgentHandler)


def carry(stream, peer) -> None:
    """Carry bytes between the coordinator's stream and a pipe's socket until
    one of them ends — and end both. Nothing is framed here: what is read
    goes out as it came, and the receiver sees the same bytes in the same
    order. The pipe's end closing raises :class:`PipeEnded`; the coordinator's
    stream failing raises what it raised, so its close code is still read."""
    gone, done = threading.Event(), threading.Event()

    def uplink():
        try:
            while not done.is_set():
                readable, _, _ = select.select([peer], [], [], _PIPE_SLICE)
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
        stream.settimeout(_PIPE_SLICE)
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
        up.join(_PIPE_DIAL_TIMEOUT)
        peer.close()
    raise PipeEnded


def serve_stream(state: AgentState, stream) -> str | None:
    """Run the dispatch loop over any socket-shaped stream (TCP or gateway).

    Returns :data:`PIPE_ENDED` when a byte pipe closed on this device's side,
    ``None`` for every other end."""
    stream.settimeout(120)
    while True:
        try:
            message = receive(stream)
        except (TimeoutError, socket.timeout):
            # Idle keep-alive: a coordinator may compile for minutes before its
            # first frame. Transport pings own connection liveness, so a read
            # timeout is not a lease failure — keep waiting for traffic.
            continue
        except HilError as exc:
            # Protocol/version failures are terminal; answer once so a newer
            # coordinator can surface the actionable upgrade hint.
            try:
                send(stream, {"ok": False, "error": str(exc)})
            except OSError:
                pass
            return
        if check := getattr(stream, "check_lease", None):
            check()
        try:
            result = state.dispatch(stream, message)
            sections = getattr(result, "sections", ())
            send(stream, {"ok": True, **result}, sections=sections)
        except PipeEnded:
            return PIPE_ENDED
        except Exception as exc:
            # Management ops validate their candidates before touching ownership
            # (selection before lease swap, staging before blob writes), so a
            # rejected candidate is recoverable without unloading the current
            # selection or dropping the link. All other execution/contract
            # failures terminate the lease.
            preserved = isinstance(message.get("op"), str) and any(
                message["op"].startswith(prefix) for prefix in ("projects.", "blob.", "pipe.")
            ) and isinstance(exc, HilError)
            send(stream, {"ok": False, "error": str(exc),
                          **({"lease_preserved": True} if preserved else {})})
            if not preserved:
                return


class AgentHandler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(120)
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            # serve_stream keys the lease on the stream itself.
            serve_stream(self.server.state, self.request)
        except (OSError, EOFError, ValueError):
            pass
        finally:
            self.server.state.disconnect(self.request)


def _pipes(values) -> dict:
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


def _connect(options) -> int:
    """Resident outbound mode: dial the gateway and serve frames over WebSocket."""
    from .worker import WorkerBackend
    from .wsstream import connect_gateway

    root = options.root.expanduser()
    state = AgentState(options.models_dir or root / "cache" / "models",
                       WorkerBackend(options.backend, inference_timeout=options.inference_timeout),
                       root=root, pipes=options.pipes)
    token = os.environ.get("BOTLAB_HIL_TOKEN") or getpass.getpass("Gateway token: ")
    print(f"BotLab HIL agent: dialing out to {options.gateway} as device {options.device}", flush=True)
    while True:
        released, ended = False, None
        try:
            stream = connect_gateway(options.gateway, "agent", options.device, token)
        except HilError as exc:
            print(f"Gateway connection failed: {exc}", file=sys.stderr, flush=True)
            if options.retry_interval <= 0:
                return 1
        else:
            print(f"BotLab HIL agent: registered as {options.device} ({options.backend})", flush=True)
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
            elif ended == PIPE_ENDED:
                # The gateway is still there; only the service behind the
                # pipe went — the next coordinator should not wait out a
                # backoff for it.
                print("BotLab HIL agent: a pipe closed on this device; dialing again",
                      file=sys.stderr, flush=True)
        if options.retry_interval <= 0:
            return 0
        if not released and ended != PIPE_ENDED:
            time.sleep(options.retry_interval)


def _agent_unit(root: Path) -> str:
    from .service import unit_hash
    return f"botlab-agent-{unit_hash(str(root))}.service"


def _install(options) -> int:
    """Install the resident agent as a systemd user service.

    The unit runs `connect` under the installing interpreter with the token in
    a 0600 EnvironmentFile, so a reboot brings the agent back without a login
    (with lingering) or at first login (without).
    """
    from .service import check_env_token, install_service

    gateway_endpoint(options.gateway)
    if not _NAME.fullmatch(options.device):
        raise HilError("Device ID may only contain letters, digits, _ or - (1-64 chars)")
    _pipes(options.pipe)
    token = check_env_token("BOTLAB_HIL_TOKEN",
                            os.environ.get("BOTLAB_HIL_TOKEN") or getpass.getpass("Gateway token: "))
    root = options.root.expanduser().absolute()
    if any(part.is_symlink() for part in (root, *root.parents)):
        raise HilError("BotLab storage root must not contain symlinks")
    root = root.resolve()
    summary = install_service(
        _agent_unit(root), f"BotLab HIL gateway agent ({options.device})",
        [sys.executable, "-m", "botlab.hil.agent", "connect",
         "--gateway", options.gateway, "--device", options.device,
         "--root", str(root), "--backend", options.backend,
         *[part for pipe in options.pipe for part in ("--pipe", pipe)]],
        root / "agent" / "gateway-token.env", {"BOTLAB_HIL_TOKEN": token},
        network_online=True, enable_linger=options.enable_linger)
    _report_install(summary)
    return 0 if summary["linger_error"] is None else 1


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
              "sudo loginctl enable-linger $USER")


def _uninstall(options) -> int:
    from .service import uninstall_service

    root = options.root.expanduser().resolve()
    summary = uninstall_service(_agent_unit(root), root / "agent" / "gateway-token.env")
    print(f"Removed {summary['unit']} and {summary['env_file']}; "
          "deployed projects under the root are untouched.")
    return 0


def _add_pipe(parser):
    parser.add_argument("--pipe", action="append", default=[], metavar="NAME=HOST:PORT",
                        help="a byte pipe to a service on this device, by name, which the "
                             "coordinator opens with pipe.open (repeatable)")


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["connect"]:
        parser = argparse.ArgumentParser(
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
            options.pipes = _pipes(options.pipe)
        except HilError as exc:
            print(f"botlab-agent connect: {exc}", file=sys.stderr)
            return 1
        return _connect(options)
    if argv[:1] in (["install"], ["uninstall"]):
        install = argv[0] == "install"
        parser = argparse.ArgumentParser(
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
            print(f"botlab-agent {argv[0]}: {exc}", file=sys.stderr)
            return 1
    if argv[:1] == ["serve"]:
        argv.pop(0)
    parser = argparse.ArgumentParser(description="Serve a BotLab HIL target on a trusted network")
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
        pipes = _pipes(options.pipe)
    except HilError as exc:
        print(f"botlab-agent serve: {exc}", file=sys.stderr)
        return 1
    from .worker import WorkerBackend
    root = options.root.expanduser()
    state = AgentState(options.models_dir or root / "cache" / "models",
                       WorkerBackend(options.backend, inference_timeout=options.inference_timeout),
                       root=root, pipes=pipes)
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
    raise SystemExit("Use omo serve --device ID for controller HIL.")
