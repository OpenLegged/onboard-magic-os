"""Device gateway for hosted HIL: relays opaque HIL v1 frames between the
local coordinator and resident board agents that dial out.

The gateway never parses HIL frames — pairing and byte relay only — so the
inference path inherits no Control-command semantics: no receipts, no retry,
no task table. The shared bearer token arrives in the ``Authorization`` header
or as a leading ``{"type": "gateway-auth", "token": ...}`` text frame. An SSH
helper can use the bearer header on ``/session/<device>`` to authorize a single
browser origin for that device while the helper stays connected. Origin limits
which web pages can use the tunnel. Local native clients can set arbitrary
headers, so both ends of the loopback-only SSH forward must be trusted.

Pairing rules:
- one agent per device ID: a re-registration takes over and closes the old
  agent connection together with its paired coordinator (device restart);
- one coordinator per device: a second coordinator is refused ("device busy");
- either side disappearing closes the other: a coordinator that completes its
  close handshake releases the agent for an immediate redial (close code
  ``LEASE_RELEASE_CLOSE_CODE``), while an abnormal drop leaves the agent on
  its retry-interval backoff.
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import os
import re
import secrets
import sys
import threading
from pathlib import Path

from .protocol import GATEWAY_LOOPBACK_HOSTS, LEASE_RELEASE_CLOSE_CODE, MAX_FRAME_BYTES, HilError

RECV_TIMEOUT = 600
AUTH_TIMEOUT = 5


def valid_browser_origin(origin: str) -> bool:
    """Accept one serialized HTTPS origin or a loopback HTTP origin."""
    if not isinstance(origin, str):
        return False
    match = re.fullmatch(
        r"(https?)://([a-z0-9.-]{1,253}|\[[a-f0-9:]{2,39}\])(?::([1-9][0-9]{0,4}))?", origin)
    if not match or (match[3] and int(match[3]) > 65535):
        return False
    scheme, host, _ = match.groups()
    if host.startswith("[") or re.fullmatch("[0-9.]+", host):
        try:
            address = ipaddress.ip_address(host.strip("[]"))
        except ValueError:
            return False
        if str(address) != host.strip("[]"):
            return False
        return scheme == "https" or address.is_loopback
    if not all(re.fullmatch("[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?", label)
               for label in host.split(".")):
        return False
    return scheme == "https" or host == "localhost"


def _parse_path(path: str) -> tuple[str, str] | None:
    if not path.startswith("/"):
        return None
    parts = path.split("/")
    if len(parts) != 3 or parts[1] not in ("agent", "device", "session") or not parts[2]:
        return None
    return parts[1], parts[2]


class _Agent:
    def __init__(self, websocket):
        self.websocket = websocket
        self.host = None
        self.closed = threading.Event()


class _Grant:
    """One device and origin, shared only by identical authorizations."""

    def __init__(self):
        self.owners = 0
        self.hosts = set()


def _auth_message(websocket):
    try:
        return websocket.recv(timeout=AUTH_TIMEOUT)
    except TimeoutError:
        websocket.close(1008, "gateway authentication timeout")
    except Exception:
        return None


class Gateway:
    def __init__(self, token: str):
        self.token = token
        self.lock = threading.Lock()
        self.agents: dict[str, _Agent] = {}
        self.grants: dict[tuple[str, str], _Grant] = {}

    # -- websockets.sync.server plumbing -----------------------------------

    def handler(self, websocket):
        route = _parse_path(websocket.request.path)
        if route is None:
            websocket.close(1008, "unknown gateway path")
            return
        channel, device = route
        headers = websocket.request.headers.get_all("Authorization")
        origins = websocket.request.headers.get_all("Origin")
        if len(origins) > 1 or (origins and not valid_browser_origin(origins[0])):
            websocket.close(1008, "invalid browser origin")
            return
        master = len(headers) == 1 and secrets.compare_digest(
            headers[0].encode("utf-8", "surrogatepass"), f"Bearer {self.token}".encode())
        if channel == "session":
            if master:
                self._session(websocket, device)
            else:
                websocket.close(1008, "invalid gateway token")
            return
        if not master:
            first = _auth_message(websocket)
            if first is None:
                return
            if channel == "device" and origins and not headers and isinstance(first, bytes):
                # Browsers using a live SSH grant start with the normal HIL
                # hello. Keep the original bytes intact for the agent.
                self._device(websocket, device, origin=origins[0], first=first)
                return
            if not self._frame_auth(first):
                websocket.close(1008, "invalid gateway token")
                return
            del first
        if channel == "agent":
            self._agent(websocket, device)
        else:
            self._device(websocket, device)

    def _frame_auth(self, message) -> bool:
        if isinstance(message, str):
            try:
                frame = json.loads(message)
            except (ValueError, RecursionError):
                frame = None
            if isinstance(frame, dict) and frame.get("type") == "gateway-auth" \
                    and isinstance(frame.get("token"), str):
                return secrets.compare_digest(
                    frame["token"].encode("utf-8", "surrogatepass"), self.token.encode())
        return False

    def _session(self, websocket, device: str) -> None:
        origin = _auth_message(websocket)
        if origin is None:
            return
        if not valid_browser_origin(origin):
            websocket.close(1008, "invalid browser origin")
            return
        key = device, origin
        with self.lock:
            grant = self.grants.setdefault(key, _Grant())
            grant.owners += 1
        try:
            websocket.send("ready")
            websocket.recv()  # only ping/pong and close are allowed after registration
        except Exception:
            return
        finally:
            with self.lock:
                grant.owners -= 1
                if not grant.owners:
                    del self.grants[key]
                hosts = tuple(grant.hosts) if not grant.owners else ()
            for host in hosts:
                host.close(1008, "gateway session ended")
        websocket.close(1008, "unexpected session data")

    # -- registration -------------------------------------------------------

    def _agent(self, websocket, device):
        agent = _Agent(websocket)
        with self.lock:
            previous = self.agents.get(device)
            if previous is not None and not previous.closed.is_set():
                # Device restart or redeploy: the new resident agent wins and
                # the displaced pairing dies with it.
                previous.closed.set()
                previous.websocket.close(1012, "device re-registered")
            self.agents[device] = agent
        try:
            while not agent.closed.is_set():
                try:
                    message = websocket.recv(timeout=RECV_TIMEOUT)
                except TimeoutError:
                    continue
                except Exception:
                    break
                if isinstance(message, str):
                    websocket.close(1008, "binary frames required")
                    break
                with self.lock:
                    host = agent.host
                if host is None:
                    # Coordinators speak first (hello); unsolicited agent
                    # traffic before pairing violates the contract.
                    websocket.close(1008, "agent spoke before pairing")
                    break
                try:
                    host.send(message)
                except Exception:
                    break
        finally:
            with self.lock:
                if self.agents.get(device) is agent:
                    del self.agents[device]
            agent.closed.set()
            host = agent.host
            if host is not None:
                host.close(1011, "device agent disconnected")

    def _device(self, websocket, device, *, origin: str | None = None, first: bytes | None = None):
        # Imported as late as `serve` in main(): the module stays importable
        # without the websockets extra.
        from websockets.exceptions import ConnectionClosedOK

        # Resolve an origin grant and claim the device atomically with
        # respect to revocation. Never close a client while holding this lock.
        error = None
        with self.lock:
            grant = self.grants.get((device, origin)) if origin is not None else None
            agent = self.agents.get(device)
            if origin is not None and grant is None:
                error = "browser session unavailable"
            elif agent is None or agent.closed.is_set():
                error = "unknown device"
            elif agent.host is not None:
                error = "device busy"
            else:
                agent.host = websocket
                if grant is not None:
                    grant.hosts.add(websocket)
        if error:
            websocket.close(1008, error)
            return
        released = False
        try:
            while not agent.closed.is_set():
                try:
                    if first is None:
                        message = websocket.recv(timeout=RECV_TIMEOUT)
                    else:
                        message, first = first, None
                except TimeoutError:
                    continue
                except ConnectionClosedOK:
                    # A completed close handshake is a deliberate disconnect;
                    # the agent should redial now, not back off.
                    released = True
                    break
                except Exception:
                    break
                if grant is not None and not grant.owners:
                    break  # discard a queued frame after revocation
                if isinstance(message, str):
                    websocket.close(1008, "binary frames required")
                    break
                try:
                    agent.websocket.send(message)
                except Exception:
                    break
        finally:
            # A leaving coordinator still ends the device link — the HIL lease
            # is per agent connection, exactly like the TCP transport. A clean
            # goodbye asks the agent to redial at once; anything abnormal
            # leaves the agent its retry-interval backoff.
            with self.lock:
                if grant is not None:
                    grant.hosts.discard(websocket)
                agent.host = None
                agent.closed.set()
            websocket.close()
            agent.websocket.close(
                LEASE_RELEASE_CLOSE_CODE if released else 1011,
                "coordinator disconnected")


GATEWAY_UNIT = "botlab-hil-gateway.service"


def _install(options) -> int:
    """Install the gateway as a systemd user service with a pinned token.

    A service must not generate a fresh random token per restart — that would
    silently invalidate every enrolled agent — so the token is pinned from
    BOTLAB_HIL_GATEWAY_TOKEN or an interactive prompt into a 0600 env file.
    """
    import getpass

    from .service import check_env_token, install_service

    token = check_env_token("BOTLAB_HIL_GATEWAY_TOKEN",
                            os.environ.get("BOTLAB_HIL_GATEWAY_TOKEN")
                            or getpass.getpass("Gateway token to pin: "))
    exec_argv = [sys.executable, "-m", "botlab.hil.gateway",
                 "--host", options.host, "--port", str(options.port)]
    try:
        summary = install_service(
            GATEWAY_UNIT, "BotLab HIL device gateway",
            exec_argv, Path.home() / ".config/botlab/gateway-token.env",
            {"BOTLAB_HIL_GATEWAY_TOKEN": token}, enable_linger=options.enable_linger)
    except HilError as exc:
        print(f"botlab-hil-gateway install: {exc}", file=sys.stderr)
        return 1
    print(f"Installed {summary['unit']} with a pinned token ({summary['env_file']}, 0600)")
    print(f"  unit:  {summary['unit_file']}")
    print(f"  starts at login; logs: journalctl --user -u {summary['unit']} -f")
    if summary["autostart"]:
        print("  autostart at boot: yes (lingering enabled)")
    else:
        print("  autostart at boot: no — a user service only starts at login.")
        print("  to start at boot without a login, run: sudo loginctl enable-linger $USER")
    return 0 if summary["linger_error"] is None else 1


def _uninstall(options) -> int:
    from .service import uninstall_service

    try:
        summary = uninstall_service(GATEWAY_UNIT, Path.home() / ".config/botlab/gateway-token.env")
    except HilError as exc:
        print(f"botlab-hil-gateway uninstall: {exc}", file=sys.stderr)
        return 1
    print(f"Removed {summary['unit']} and {summary['env_file']}")
    return 0


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] in (["install"], ["uninstall"]):
        install = argv[0] == "install"
        parser = argparse.ArgumentParser(
            description=("Install" if install else "Remove")
                      + " the gateway as a systemd user service with a pinned token")
        parser.add_argument("--host", default="127.0.0.1", choices=GATEWAY_LOOPBACK_HOSTS,
                            help="loopback bind address; use SSH forwarding for remote clients")
        parser.add_argument("--port", type=int, default=50060)
        if install:
            parser.add_argument("--enable-linger", action="store_true",
                                help="also enable user lingering so the service starts at "
                                     "boot without a login (may need sudo)")
        options = parser.parse_args(argv[1:])
        return (_install if install else _uninstall)(options)
    parser = argparse.ArgumentParser(
        description="Relay HIL device traffic for board agents dialing out")
    parser.add_argument("--host", default="127.0.0.1", choices=GATEWAY_LOOPBACK_HOSTS,
                        help="loopback bind address; use SSH forwarding for remote clients")
    parser.add_argument("--port", type=int, default=50060)
    parser.add_argument("--print-token", action="store_true",
                        help="print the shared token at startup (operator channel only)")
    options = parser.parse_args(argv)
    try:
        from websockets.sync.server import serve
    except ImportError as exc:
        raise HilError('The gateway needs websockets. See https://github.com/OpenLegged/onboard-magic-os/blob/main/docs/hil-assistant.en.md') from exc
    token = os.environ.get("BOTLAB_HIL_GATEWAY_TOKEN") or secrets.token_urlsafe(32)
    gateway = Gateway(token)
    try:
        server = serve(gateway.handler, options.host, options.port,
                       max_size=MAX_FRAME_BYTES, compression=None,
                       ping_interval=20, ping_timeout=20)
    except OSError as error:
        print(f"Gateway cannot listen on {options.host}:{options.port}: {error}", file=sys.stderr)
        return 2
    port = server.socket.getsockname()[1]
    host = f"[{options.host}]" if ":" in options.host else options.host
    print(f"BotLab HIL gateway: ws://{host}:{port}", file=sys.stderr, flush=True)
    print(f"Agent enrollment: botlab-agent connect --gateway ws://{host}:{port} "
          f"--device <id>", file=sys.stderr, flush=True)
    if options.print_token:
        print(f"Token: {token}", file=sys.stderr, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
