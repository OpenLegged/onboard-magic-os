"""Select the device's ROS environment before starting the BotLab gateway."""

from __future__ import annotations

import logging
import os
import sys
from argparse import Namespace
from contextlib import contextmanager, nullcontext
from importlib import import_module
from pathlib import Path
from urllib.parse import urlsplit

from .._errors import OmoError


def include_system_packages() -> None:
    """Let Debian's ROS packages find dependencies behind the release's venv."""
    system = "/usr/lib/python3/dist-packages"
    if sys.platform == "linux" and system not in sys.path and Path(system).is_dir():
        sys.path.append(system)


def _configured_version() -> int | None:
    for key in ("OMO_ROS_VERSION", "ROS_VERSION"):
        value = os.environ.get(key)
        if value:
            if value not in ("1", "2"):
                raise OmoError(f"{key} must be 1 or 2")
            return int(value)
    return None


def _available_ros():
    """Prefer ROS 2 unless selected explicitly. Only an absent module permits fallback."""
    selected = _configured_version()
    for version in ((selected,) if selected else (2, 1)):
        package = "rospy" if version == 1 else "rclpy"
        if version == 1 and sys.version_info >= (3, 11):
            # Keep Python's caller lookup for rospy warnings. Older rosgraph
            # loggers can loop forever walking frames on modern Python.
            logging.getLogger("rosout")
        try:
            return version, import_module(package)
        except (ImportError, OSError) as error:
            if not isinstance(error, ModuleNotFoundError) or error.name != package:
                raise OmoError(f"Cannot load the installed ROS {version} Python runtime: {error}") from error
    return None


def ros_version() -> int:
    """Report the selected backend, including the default for offline tools."""
    if selected := _configured_version():
        return selected
    available = _available_ros()
    return available[0] if available else 2


def require_ros():
    """Load only the selected middleware and fail explicitly if unavailable."""
    include_system_packages()
    if available := _available_ros():
        return available[1]
    version = _configured_version() or 2
    raise OmoError(
        f"ROS {version} is not available to this interpreter; start it from a ROS {version} shell "
        "(source /opt/ros/<distro>/setup.bash)"
    )


_LOOPBACK = {1: {"ROS_IP": "127.0.0.1", "ROS_HOSTNAME": None}, 2: {"ROS_LOCALHOST_ONLY": "1"}}
_device_env: dict[str, str | None] = {}


def _apply(env, settings):
    for key, value in settings.items():
        if value is None:
            env.pop(key, None)
        else:
            env[key] = value


def configure_managed_host(env):
    """Limit the paired HIL controller process to the gateway's local transport."""
    _apply(env, _LOOPBACK[ros_version()])


def restore_device_environment(env):
    """Let physical sessions keep the board's original ROS network settings."""
    _apply(env, _device_env)


@contextmanager
def _loopback(version):
    # rospy reads the bind address lazily for every incoming TCPROS connection.
    # Retain this override for the gateway's lifetime, unlike rclpy.init.
    overrides = _LOOPBACK[version]
    previous = {key: os.environ.get(key) for key in overrides}
    if version == 1:
        _device_env.update(previous)
    try:
        _apply(os.environ, overrides)
        yield
    finally:
        _apply(os.environ, previous)
        if version == 1:
            _device_env.clear()


def _require_local_master():
    try:
        master = urlsplit(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
        if (master.scheme != "http" or master.hostname not in ("localhost", "127.0.0.1", "::1")
                or master.username is not None or not master.port):
            raise ValueError
    except ValueError as exc:
        raise OmoError("Paired ROS 1 simulation requires a loopback ROS_MASTER_URI") from exc


@contextmanager
def ros_session(*, managed=False, host=False):
    """One process lifetime. rospy initializes lazily on the first attached run."""
    ros = require_ros()
    if ros_version() == 1:
        from .ros1 import shutdown_ros1

        with _loopback(1) if managed else nullcontext():
            try:
                yield
            finally:
                shutdown_ros1()
        return

    options = {}
    if host or managed:
        # A host must retain its bus long enough to send STOP on interrupt.
        from rclpy.signals import SignalHandlerOptions

        options["signal_handler_options"] = SignalHandlerOptions.NO
    if managed:
        with _loopback(2):
            ros.init(args=[], **options)
    else:
        ros.init(**options)
    try:
        yield
    finally:
        ros.try_shutdown()


def create_node(name, managed_namespace=None):
    """Create run-scoped topics inside the process's selected ROS context."""
    if ros_version() == 1:
        from .ros1 import Ros1Node

        if managed_namespace is not None:
            from .ros1_native import open_ros1_node

            _require_local_master()
            return open_ros1_node(name)
        return Ros1Node(name)
    if managed_namespace is not None:
        from .native import simulation_node

        return simulation_node(name, managed_namespace)
    from rclpy.node import Node

    return Node(name)


@contextmanager
def ros_node(name, *, host=False, managed_namespace=None):
    """Standalone commands own both the process context and their single node."""
    with ros_session(managed=managed_namespace is not None, host=host):
        node = create_node(name, managed_namespace)
        try:
            yield node
        finally:
            node.destroy_node()


def use_ros_for_service(args: Namespace) -> bool:
    """Use ROS for paired devices when installed, and always for explicit ros serve."""
    if args.command == "serve" and args.device is None:
        return False
    include_system_packages()
    if args.command == "ros":
        # This is also the re-entry path. The service must now load ROS or fail.
        return True
    if _available_ros():
        return True

    from ..real.ros_port import ros_command

    # Rebuild arguments from the parsed service options. A caller can supply
    # argv to main(), and shell metacharacters in paths must remain literal.
    argv = [sys.executable, "-m", "omo", "ros", "serve", "--device", args.device,
            "--namespace", args.namespace, "--timeout", repr(args.timeout)]
    if args.direct:
        argv.append("--direct")
    if args.direct_token_file is not None:
        argv.extend(("--direct-token-file", str(args.direct_token_file)))
    for option in ("listen", "root", "inspection"):
        value = getattr(args, option)
        if value is not None:
            argv.extend((f"--{option}", str(value)))
    command = ros_command(argv)
    if command == argv:
        if (os.environ.get("ROS_DISTRO") or _configured_version()
                or any(Path("/opt/ros").glob("*/setup.bash"))):
            raise OmoError("Cannot select a ROS installation. Set OMO_ROS_SETUP to its absolute setup.bash path.")
        return False
    try:
        os.execv(command[0], command)
    except OSError as error:
        raise OmoError(f"Cannot load the board's ROS environment: {error}") from error
