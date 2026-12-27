"""Shared inert fixtures and helpers used across the OMO test modules."""
from __future__ import annotations

from omo import transport
from omo.adapter.manifest import _validate_profile
from omo.authority import CommandResult, acquire, release
from omo.bus import INFO, STATE, MemoryBus
from omo.contract import AdapterInfo, CommandFrame, InputStatus, RobotState
from omo.real.sender import Sender
from omo.real.supervisor import MotionConsent, Supervisor
from tests.omo.conftest import complete_document, direct_document

BOTH = ("mc", "policy_runtime")
START = [("down", name) for name in BOTH]
STOP = [("up", name) for name in reversed(BOTH)]


class Clock:
    """A clock that only moves when someone sleeps."""

    def __init__(self):
        self.now = 0.0
        self.sleeps = []

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += seconds


class Board:
    def __init__(self, running=()):
        self.running = set(running)
        self.calls = []
        self.timeouts = []
        self.fail = {}

    def runner(self, argv, timeout):
        argv = tuple(argv)
        self.calls.append(argv)
        self.timeouts.append(timeout)
        if argv in self.fail:
            return CommandResult(self.fail[argv])
        verb, name = argv
        if verb == "down":
            self.running.discard(name)
        elif verb == "up":
            self.running.add(name)
        else:
            raise AssertionError(f"unexpected command {argv}")
        return CommandResult(0)


def take(board: Board, declared, clock: Clock, **kwargs):
    return acquire(declared, board.runner, clock=clock, sleep=clock.sleep, **kwargs)


def give_back(board: Board, declared, authority, clock: Clock, **kwargs):
    return release(authority, declared, board.runner, clock=clock, sleep=clock.sleep, **kwargs)


def _profile():
    doc = direct_document()
    demo = complete_document()
    for section in ("lifecycle", "protection", "selfcheck", "behaviors"):
        doc[section] = demo[section]
    doc["robot"]["model_asset"] = demo["robot"]["model_asset"]
    doc["limits"]["slew"] = {"joint0": 1, "joint1": 1}
    doc["io"]["joint_state"]["fields"].update(
        manual_takeover="manual", stopped="is_stopped", device_ok="healthy",
    )
    doc["io"]["services"]["stop"] = {
        "node": "/bench/driver", "service": "/bench/stop", "type": "std_srvs/srv/Trigger",
    }
    doc["protection"]["sender_watchdog"].update(ttl_s=0.3, health_s=0.3)
    doc["protection"]["stop_receipt"].update(accepted="success", timeout_s=0.1)
    return _validate_profile(doc)


def _arm(port):
    guard = Supervisor(port.manifest, "demo", 1, "s1", ttl_s=0.3, health_s=0.3, confirmation_s=0.1)
    consent = MotionConsent("demo", 1)
    seat = take(Board(running=BOTH), port.manifest.lifecycle, Clock())
    inspection, health = port.inspect_health()
    guard.arm(inspection, seat, health, consent)
    port.enable(guard)
    return Sender(guard, send=port.send, stop=port.stop)


BROWSER = AdapterInfo.browser(nq=1, nv=1, nu=1, control_period=.02, timestep=.005)
INITIAL = RobotState("sim", 1, 0, 0, "idle", (), (InputStatus("simulation", True),),
                     qpos=(0.0,), qvel=(0.0,))
FRAME = CommandFrame("sim", 1, "session", "c", "task", 1, 0.04, mode="botlab", output={"ctrl": [0.0]})


class Page(MemoryBus):
    connected = True
    connection = 1

    def publish(self, topic, text, *, keep=False, expected_connection=None):
        if expected_connection is None or expected_connection == self.connection:
            super().publish(topic, text, keep=keep)

    def handshake(self):
        self.publish(INFO, transport.encode_info(BROWSER))
        self.publish(STATE, transport.encode_state(INITIAL))
        self.spin(0.01)
