"""The ``omo`` command line interface, run as ``python -m omo``.

- ``omo adapter check PROJECT`` — load a BotLab project's Sim2Real profile and
  check it for completeness. Fields left ``null`` are listed as pending;
  the runtime does not start output with a pending manifest. The exit status
  is 0 when complete, 2 when fields are pending and 1 when the manifest is
  invalid.
- ``omo adapter ownership PROJECT_ID`` — review, approve or revoke a deployed
  project's lifecycle steps on this board, without running them.
- ``omo sim PROJECT --seconds N`` — run a BotLab project through the whole
  chain in simulation: control graph, typed command, MuJoCo adapter. The exit
  status is 0 when the run ended in standby and 1 when it faulted.
- ``omo ros sim PROJECT`` — the same MuJoCo adapter as a ROS node, and
  ``omo ros host PROJECT --seconds N`` — the same control host driving it
  over ROS, from another process or another machine. Needs ROS 1 or ROS 2.
- ``omo ros relay --to HOST:PORT`` — between that host's ROS topics and a
  byte stream, so that it drives an adapter that is not on ROS: the
  simulated robot behind ``omo wire sim``, or ``--listen`` to wait for it.
  Needs ROS 1 or ROS 2.
- ``omo start``, ``omo status`` and ``omo token`` — start the installed board
  service, check its state or view its direct token. Use ``omo start --autostart``
  to keep OMO running after logout and start it at boot.
- ``omo serve --device ID`` — one board gateway and web simulation
  service, with each project running in its own controller process. Uses
  ROS 1 or ROS 2 when available and a local connection on PCs without ROS.
  Managed boards also listen on private interfaces with their own pairing credential.
- ``omo ros serve --listen HOST:PORT`` — the device's service for the
  full-controller HIL: that relay's stream, and on it the management of the
  control host's runs (``omo.manage``) — the page deploys a project, starts
  and stops ``omo ros host`` on it, and reads what it printed. Needs ROS 1 or ROS 2.
- ``omo wire sim PROJECT`` — the same adapter behind a byte stream, and
  ``omo wire host PROJECT --to HOST:PORT --seconds N`` — the same control
  host over it, from another process or another machine. Needs no ROS.

Nothing here knows about a specific robot.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
from pathlib import Path

from . import __version__, affinity
from ._errors import OmoError
from .acceleration import cli as acceleration

_OPEN_FAILURES = (OmoError, RuntimeError, ValueError, FileNotFoundError)
_PROFILE_HELP = "BotLab project directory or its config/sim2real.yaml file"


def _cmd_adapter_check(args: argparse.Namespace) -> int:
    from .adapter.manifest import load_manifest

    manifest = load_manifest(args.path)
    if args.json:
        print(
            json.dumps(
                {
                    "adapter": manifest.document["adapter"],
                    "ready": manifest.ready,
                    "pending": list(manifest.pending),
                },
                indent=2,
            )
        )
    else:
        unknown = "(pending)"
        interface = manifest.document["adapter"]["interface_version"]
        print(
            f"adapter {manifest.id or unknown} {manifest.version or unknown} "
            f"(interface {unknown if interface is None else interface})"
        )
        print(f"ready: {'yes' if manifest.ready else 'no'}")
        for item in manifest.pending:
            print(f"pending: {item}")
    return 0 if manifest.ready else 2


def _describe(host) -> None:
    project, adapter = host.project, host.adapter
    layout = (f"{adapter.info.dimensions['nu']} actuator inputs" if adapter.remote and adapter.info.web_hil
              else f"{len(adapter.joints)} joints ({', '.join(adapter.joints)})")
    print(
        f"{project.name}: {layout}, "
        f"control {project.control_hz} Hz, physics {project.physics_hz} Hz"
    )


def _print_summary(summary) -> None:
    print(
        f"ran {summary.seconds:g} s: {summary.steps} control steps, "
        f"{summary.accepted} commands accepted, {summary.rejected} refused"
    )
    print(f"host: {summary.state}" + (f" — {summary.reason}" if summary.reason else ""))
    if getattr(summary, "realtime", False):
        print(f"skipped: {getattr(summary, 'skipped', 0)} control periods")
    if summary.joints:
        print("joints: " + " ".join(f"{name}={value:+.6f}" for name, value in summary.joints.items()))
    print("omo-result: " + json.dumps({
        "stop_confirmed": getattr(summary, "stop_confirmed", None),
        "released": getattr(summary, "released", None),
    }))
    if summary.timings is not None:
        print(f"timings: {summary.timings}")


def _cmd_sim(args: argparse.Namespace) -> int:
    from .host import STANDBY, ControlHost

    try:
        with ControlHost(args.project) as host:
            _describe(host)
            summary = host.run(args.seconds)
    except _OPEN_FAILURES as error:
        return _error(error)
    _print_summary(summary)
    return 0 if summary.state == STANDBY else 1


def _cmd_ros_sim(args: argparse.Namespace) -> int:
    from .ros.sim import run

    try:
        return run(args.project, namespace=args.namespace, target_id=args.target_id)
    except _OPEN_FAILURES as error:
        return _error(error)


def _stopped_by_an_interrupt(host) -> int:
    """Ctrl-C, or the service that started this host ending its run: the host
    sends its stop frame as a run's end does and says what it did — no
    traceback. 130 is what a shell reports for Ctrl-C. A host still opening
    (``None``) commanded nothing, so it has nothing to take back."""
    from .host import RUNNING, STOPPING

    if host is not None and host.state in (RUNNING, STOPPING):
        summary = host.interrupt()
        _print_summary(summary)
        if getattr(summary, "stop_confirmed", None) is False:
            return 1
    else:
        print(f"host: {'opening' if host is None else host.state} — stopped by an interrupt")
    return 130


def _run_remote(host, seconds: float, *, terminate: bool = False) -> int:
    """Let an outstanding ROS spin or wire write finish before sending STOP.

    ``terminate`` has a SIGTERM end the run the way Ctrl-C does — the service
    that started this host sends one when an interrupt goes unanswered — so
    a host that still can hands its link back before it goes."""
    from .host import STANDBY

    main = threading.current_thread() is threading.main_thread()

    def deferred(*_):
        host.adapter.request_interrupt()

    previous = signal.signal(signal.SIGINT, deferred) if main else None
    previous_term = signal.signal(signal.SIGTERM, deferred) if terminate and main else None
    try:
        summary = host.run(seconds)
        _print_summary(summary)
        return 0 if summary.state == STANDBY else 1
    except KeyboardInterrupt:
        # Keep deferring a second interrupt until the stop receipt arrives.
        return _stopped_by_an_interrupt(host)
    finally:
        if main:
            signal.signal(signal.SIGINT, previous)
            if previous_term is not None:
                signal.signal(signal.SIGTERM, previous_term)


def _cmd_ros_host(args: argparse.Namespace) -> int:
    from .bus import COMMAND, RESET, STATE
    from .host import ControlHost
    from .remote import RemoteAdapter
    from .ros.bus import RosBus
    from .ros.runtime import ros_node

    host = bus = None
    with ros_node("omo_host", host=True, managed_namespace=args.namespace if args.managed else None) as node:
        try:
            if args.managed:
                from .ros.managed import controller_bus
                bus = controller_bus(node, args.namespace, args.timeout)
            else:
                bus = RosBus(node, args.namespace, publish=(COMMAND, RESET))
            adapter = RemoteAdapter(bus, timeout_s=args.timeout)
            with ControlHost(args.project, adapter=adapter) as host:
                _describe(host)
                print(f"adapter: state on {bus.name(STATE)}, commands on {bus.name(COMMAND)}")
                return _run_remote(host, args.seconds)
        except KeyboardInterrupt:
            return _stopped_by_an_interrupt(host)
        except _OPEN_FAILURES as error:
            return _error(error)
        finally:
            if bus is not None:
                bus.dispose()


def _cmd_ros_serve(args: argparse.Namespace) -> int:
    from .ros.runtime import use_ros_for_service
    from .ros.serve import run

    try:
        default = "127.0.0.1:50060" if args.device is not None else "127.0.0.1:8766"
        return run(
            _address(args.listen if args.listen is not None else default), args.root,
            namespace=args.namespace, timeout=args.timeout, device=args.device,
            local=not use_ros_for_service(args), inspection=args.inspection,
            direct_token_file=args.direct_token_file,
        )
    except _OPEN_FAILURES as error:
        return _error(error)


def _cmd_ros_relay(args: argparse.Namespace) -> int:
    from .ros.relay import run

    try:
        return run(
            _address(args.listen or args.to),
            listen=args.listen is not None,
            namespace=args.namespace,
        )
    except _OPEN_FAILURES as error:
        return _error(error)


def _cmd_wire_sim(args: argparse.Namespace) -> int:
    from .wire.sim import run

    try:
        return run(
            args.project, address=_address(args.listen), pace=args.pace, target_id=args.target_id
        )
    except _OPEN_FAILURES as error:
        return _error(error)


def _cmd_wire_host(args: argparse.Namespace) -> int:
    # Behind the paired service, a controller that chose no CPUs of its own loads on every CPU the
    # service may use and goes back to what it inherited before its first control period. This is
    # before the imports below, which are the first of that loading.
    loading = None
    if args.load_cpus is not None:
        if args.local_fd is None:
            raise OmoError("--load-cpus is given by the paired service, with --local-fd")
        loading = affinity.Loading(args.load_cpus)
    from .host import ControlHost
    from .remote import RemoteAdapter
    from .wire.bus import WireBus

    host = None
    try:
        if args.local_fd is not None:
            # Behind the paired service: it handed over the page link (the socket the
            # page is on, with the record keys and counts) on a descriptor of its own.
            from .local import run_direct

            if args.page_fd is None:
                raise OmoError("a controller behind the paired service is given the page link too (--page-fd)")
            return run_direct(args.project, args.local_fd, args.page_fd, timeout=args.timeout,
                              seconds=args.seconds, describe=_describe, run=_run_remote, loading=loading)
        address = _address(args.to)
        bus = WireBus()
        bus.dial(*address)
        try:
            adapter = RemoteAdapter(bus, timeout_s=args.timeout)
            with ControlHost(args.project, adapter=adapter) as host:
                _describe(host)
                print(f"adapter: {adapter.target_id} at {address[0]}:{address[1]}")
                return _run_remote(host, args.seconds)
        finally:
            bus.close()
    except KeyboardInterrupt:
        return _stopped_by_an_interrupt(host)
    except _OPEN_FAILURES as error:
        return _error(error)


def _address(text: str) -> tuple[str, int]:
    """``host:port``, as the wire takes it."""
    host, _, port = text.rpartition(":")
    if not host or not port.isdigit() or not 0 <= int(port) < 65536:
        raise OmoError(f"{text!r} is not a host:port")
    return host, int(port)


def _error(error: BaseException) -> int:
    print(f"omo: error: {error}", file=sys.stderr)
    return 1


def _host_duration(parser):
    duration = parser.add_mutually_exclusive_group()
    duration.add_argument("--seconds", type=float, default=2.0, help="time to run (default: 2)")
    duration.add_argument("--until-stopped", dest="seconds", action="store_const", const=None,
                          help="run the simulator until stopped, completed or disconnected")


def _register_adapter_commands(commands):
    ownership = commands.add_parser(
        "ownership", help="review project start and stop steps locally without running them",
        allow_abbrev=False,
    )
    ownership.add_argument("project_id", metavar="PROJECT_ID", help="deployed BotLab project ID")
    ownership.add_argument("--root", type=Path, default=Path("~/botlab"),
                           help="deployment store (default: ~/botlab)")
    decision = ownership.add_mutually_exclusive_group()
    decision.add_argument("--approve", metavar="SHA256", help="approve the reviewed fingerprint on this board")
    decision.add_argument("--revoke", action="store_true", help="remove this project's local approval")
    ownership.set_defaults(func=_cmd_ownership)

    for action, help_text in (
        ("list-io", "list expected endpoints offline"),
        ("inspect", "read the ROS graph and optionally sample inputs; never publish"),
        ("replay", "map a recording and optionally compute proposals offline"),
    ):
        parser = commands.add_parser(action, help=help_text)
        parser.add_argument("path", type=Path, help=_PROFILE_HELP)
        parser.add_argument("--json", action="store_true", help="emit a JSON report")
        if action == "inspect":
            parser.add_argument("--timeout", type=float, default=6.0,
                                help="discovery duration and separate sample timeout, in seconds")
            parser.add_argument("--samples", type=int, default=0, help="input pairs to capture")
            parser.add_argument("--raw", action="store_true",
                                help="record samples without applying the project's calibration")
        if action == "replay":
            parser.add_argument("recording", type=Path, help="JSON report from inspect --samples")
            compute = parser.add_mutually_exclusive_group()
            compute.add_argument("--compute", action="store_true",
                                 help="also run this trusted project's controller offline")
            compute.add_argument("--project", type=Path,
                                 help="explicit path to the same trusted project for offline computation")
            parser.add_argument("--reference", type=Path, help="compare with an earlier replay JSON")
            parser.add_argument("--atol", type=float, default=0, help="absolute comparison tolerance")
        if action != "list-io":
            parser.add_argument("--device-id", required=action == "replay",
                                help="actual device ID to check against the recording and profile")
        parser.set_defaults(func=_run_adapter, action=action)


def _cmd_ownership(args):
    from .ownership_approval import review

    try:
        review(args.root, args.project_id, approve=args.approve, revoke=args.revoke)
    except (OSError, ValueError) as error:
        return _error(error)
    return 0


def _run_adapter(args):
    from .real.cli import run

    return run(args)


def _cmd_board(args: argparse.Namespace) -> int:
    """Run the installed manager under its paired release, preserving the terminal."""
    import subprocess

    root = Path.home() / ".omo/runtime"
    python = root / "current/bin/python"
    manager = root / "board_services.py"
    if manager.is_symlink() or not manager.is_file() or not python.is_file():
        return _error(OmoError("Install or upgrade OMO using step 1 of the BotLab board guide first"))
    command = [str(python), "-I", str(manager), args.command]
    if args.command == "start" and args.autostart:
        command.append("--autostart")
    try:
        # No shell or captured output: what the manager prints reaches this terminal as it is.
        return subprocess.run(command).returncode
    except OSError as exc:
        return _error(exc)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="omo", description="Onboard Magic OS device runtime.")
    parser.add_argument("--version", action="version", version=f"omo {__version__}")
    commands = parser.add_subparsers(dest="command", required=True)

    for action, description in (
        ("start", "start or reuse the installed OMO board service and show connection addresses"),
        ("status", "show service state, addresses, linger and boot settings without starting OMO"),
        ("token", "show the board's direct token for LAN and USB connections"),
    ):
        board = commands.add_parser(action, help=description, description=description)
        board.set_defaults(func=_cmd_board)
        if action == "start":
            board.add_argument(
                "--autostart", action="store_true",
                help="enable lingering for this account and enable omo-hil.target so OMO "
                     "stays running after logout and starts at boot. May try sudo -n for loginctl enable-linger",
            )

    from . import tasks
    tasks.register(commands)
    acceleration.register(commands)

    adapter = commands.add_parser("adapter", help="inspect a BotLab project's Sim2Real profile")
    adapter_commands = adapter.add_subparsers(dest="adapter_command", required=True)
    check = adapter_commands.add_parser(
        "check", help="check project configuration and list pending fields"
    )
    check.add_argument("path", type=Path, help=_PROFILE_HELP)
    check.add_argument("--json", action="store_true", help="print a JSON document")
    check.set_defaults(func=_cmd_adapter_check)
    _register_adapter_commands(adapter_commands)

    sim = commands.add_parser("sim", help="run a BotLab project through the chain in simulation")
    sim.add_argument("project", help="BotLab project directory")
    sim.add_argument(
        "--seconds", type=float, default=2.0, help="simulated time to run (default: 2)"
    )
    acceleration.add_selection(sim)
    sim.set_defaults(func=_cmd_sim)

    ros = commands.add_parser("ros", help="run the chain over ROS 1 or ROS 2, host and adapter apart")
    nodes = ros.add_subparsers(dest="ros_command", required=True)
    ros_sim = nodes.add_parser("sim", help="the MuJoCo adapter as a node: it owns the physics")
    ros_sim.add_argument("project", help="BotLab project directory")
    ros_sim.add_argument("--namespace", default="/omo", help="topic namespace (default: /omo)")
    ros_sim.add_argument(
        "--target-id", default="sim", help="the id the adapter answers to (default: sim)"
    )
    ros_sim.set_defaults(func=_cmd_ros_sim)
    ros_host = nodes.add_parser("host", help="the control host as a node: it drives the adapter")
    ros_host.add_argument("project", help="BotLab project directory, the same one")
    acceleration.add_selection(ros_host)
    _host_duration(ros_host)
    ros_host.add_argument("--namespace", default="/omo", help="topic namespace (default: /omo)")
    ros_host.add_argument("--managed", action="store_true", help=argparse.SUPPRESS)
    ros_host.add_argument(
        "--timeout",
        type=float,
        default=1.0,
        help="seconds to wait for one answer from the adapter (default: 1)",
    )
    ros_host.set_defaults(func=_cmd_ros_host)
    ros_relay = nodes.add_parser(
        "relay", help="between the host's ROS topics and a byte stream: the adapter's end of it"
    )
    where = ros_relay.add_mutually_exclusive_group(required=True)
    where.add_argument("--listen", metavar="HOST:PORT", help="wait for the adapter's stream here")
    where.add_argument("--to", metavar="HOST:PORT", help="the adapter's stream, host:port")
    ros_relay.add_argument("--namespace", default="/omo", help="topic namespace (default: /omo)")
    ros_relay.set_defaults(func=_cmd_ros_relay)
    for group, description in (
        (commands, "serve BotLab locally. Paired devices use ROS 1 or ROS 2 when available"),
        (nodes, "serve BotLab projects and web simulation on a ROS 1 or ROS 2 graph"),
    ):
        service = group.add_parser("serve", help=description, description=description)
        service.add_argument("--device", help="serve this device directly on the authorized BotLab gateway")
        service.add_argument("--listen", metavar="HOST:PORT", help="gateway: 127.0.0.1:50060, local pipe: 127.0.0.1:8766")
        service.add_argument("--direct-token-file", type=Path,
                             help="managed board credential for encrypted LAN/USB access alongside SSH")
        service.add_argument("--root", type=Path, help="HIL project and run records (default: ~/botlab)")
        service.add_argument("--namespace", default="/omo", help="internal ROS topic namespace")
        service.add_argument("--timeout", type=float, default=5.0, help="simulation timeout in seconds")
        service.add_argument("--inspection", type=Path, help="local read-only inspect JSON to share")
        acceleration.add_selection(service)
        service.set_defaults(func=_cmd_ros_serve)

    from .sim.node import FRAME, PERIOD

    wire = commands.add_parser(
        "wire", help="run the chain over a byte stream, host and adapter apart; needs no ROS"
    )
    wires = wire.add_subparsers(dest="wire_command", required=True)
    wire_sim = wires.add_parser(
        "sim", help="the MuJoCo adapter behind a byte stream: it owns the physics"
    )
    wire_sim.add_argument("project", help="BotLab project directory")
    wire_sim.add_argument(
        "--listen",
        default="127.0.0.1:0",
        help="address to wait on, host:port (default: 127.0.0.1:0, a free port)",
    )
    wire_sim.add_argument(
        "--target-id", default="sim", help="the id the adapter answers to (default: sim)"
    )
    wire_sim.add_argument(
        "--pace",
        choices=(PERIOD, FRAME),
        default=PERIOD,
        help="period: the period timer runs the physics, in real time; "
        "frame: each control frame runs one period, in lockstep (default: period)",
    )
    wire_sim.set_defaults(func=_cmd_wire_sim)
    wire_host = wires.add_parser(
        "host", help="the control host: it drives the adapter over the stream"
    )
    wire_host.add_argument("project", help="BotLab project directory, the same one")
    endpoint = wire_host.add_mutually_exclusive_group(required=True)
    endpoint.add_argument("--to", help="the adapter's address, host:port")
    endpoint.add_argument("--local-fd", type=int, help=argparse.SUPPRESS)
    wire_host.add_argument("--page-fd", type=int, help=argparse.SUPPRESS)
    wire_host.add_argument("--load-cpus", help=argparse.SUPPRESS)
    acceleration.add_selection(wire_host)
    _host_duration(wire_host)
    wire_host.add_argument(
        "--timeout",
        type=float,
        default=1.0,
        help="seconds to wait for one answer from the adapter (default: 1)",
    )
    wire_host.set_defaults(func=_cmd_wire_host)
    return parser


def main(argv: list[str] | None = None) -> int:
    try:
        args = build_parser().parse_args(argv)
        # The keeper already validated the project for managed ROS and local HIL.
        standalone = ((args.func is _cmd_ros_host and not args.managed)
                      or (args.func is _cmd_wire_host and args.local_fd is None))
        with acceleration.selection(getattr(args, "accelerators", None),
                                    host_project=args.project if standalone else None,
                                    sim_project=args.project if args.func is _cmd_sim else None):
            return args.func(args)
    except OmoError as error:
        return _error(error)


if __name__ == "__main__":
    raise SystemExit(main())
