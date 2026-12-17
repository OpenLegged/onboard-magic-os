"""Select the device's ROS environment before starting the BotLab gateway."""

from __future__ import annotations

import os
import sys
from argparse import Namespace
from importlib import import_module
from pathlib import Path

from .._errors import OmoError


def include_system_packages() -> None:
    """Let Debian's ROS packages find dependencies behind the release's venv."""
    system = "/usr/lib/python3/dist-packages"
    if sys.platform == "linux" and system not in sys.path and Path(system).is_dir():
        sys.path.append(system)


def use_ros_for_service(args: Namespace) -> bool:
    """Use ROS for paired devices when installed, and always for explicit ros serve."""
    if args.command == "serve" and args.device is None:
        return False
    include_system_packages()
    if args.command == "ros":
        # This is also the re-entry path. The service must now load ROS or fail.
        return True
    try:
        import_module("rclpy")
    except (ImportError, OSError) as error:
        if not isinstance(error, ModuleNotFoundError) or error.name != "rclpy":
            raise OmoError(f"Cannot load the installed ROS 2 Python runtime: {error}") from error
    else:
        return True

    from ..real.ros_port import ros_command

    # Rebuild arguments from the parsed service options. A caller can supply
    # argv to main(), and shell metacharacters in paths must remain literal.
    argv = [sys.executable, "-m", "omo", "ros", "serve", "--device", args.device,
            "--namespace", args.namespace, "--timeout", repr(args.timeout)]
    if args.direct:
        argv.append("--direct")
    for option in ("listen", "root", "inspection"):
        value = getattr(args, option)
        if value is not None:
            argv.extend((f"--{option}", str(value)))
    command = ros_command(argv)
    if command == argv:
        if (os.environ.get("ROS_DISTRO") or os.environ.get("ROS_VERSION")
                or any(Path("/opt/ros").glob("*/setup.bash"))):
            raise OmoError("Cannot select a ROS 2 installation. Set OMO_ROS_SETUP to its absolute setup.bash path.")
        return False
    try:
        os.execv(command[0], command)
    except OSError as error:
        raise OmoError(f"Cannot load the board's ROS 2 environment: {error}") from error
