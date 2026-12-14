"""Paired BotLab HIL. One generic simulation node and namespace per run."""

from __future__ import annotations

import secrets
import threading
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import contextmanager

from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE
from ..manage import Refused
from ..web_sim import WebSimulation
from .bus import RESTART, RESTARTED, RosBus


def controller_bus(node, namespace, timeout):
    bus = RosBus(node, namespace, publish=(COMMAND, RESET, RESTARTED), lockstep_timeout=timeout)
    bus.reset_requested = None

    def restart(ticket):
        def confirm():
            bus.reset_requested = None
            bus.publish(RESTARTED, ticket)

        # RemoteAdapter processes the request at a physics boundary, after
        # the control receipt. ControlHost confirms after the new generation.
        bus.reset_requested = confirm

    bus.subscribe(RESTART, restart)
    return bus


class RosSimulation(WebSimulation):
    """The page owns physics even while its controller process is starting."""

    def __init__(self, page, namespace, timeout):
        super().__init__(None, page, timeout=timeout)
        self._prefix = namespace.rstrip("/") + "/sim"
        self._owner = self._thread = self._node = self._reset_done = None

    def _current(self):
        return self.bus is not None and self._owner == self._link and self.page.is_current(self._owner)

    def _emit(self, topic, value, *, original=None):
        if self._current():
            super()._emit(topic, value, original=original)

    @contextmanager
    def attach(self, connection):
        from .native import simulation_node

        namespace = f"{self._prefix}/run_{secrets.token_hex(12)}"
        with self._lock:
            self.check_ready()
            if self._link != connection or not self.page.is_current(connection):
                raise Refused("the simulation page disconnected")
            if self.bus is not None:
                raise Refused("the simulation already has a control host")
            self._node = simulation_node("omo_web_sim", namespace)
        try:
            with self._lock:
                bus = RosBus(self._node, namespace, publish=(INFO, STATE, RECEIPT, RESTART),
                             lockstep_timeout=self.timeout)
                self.bus, self._owner = bus, connection

                def receive(callback):
                    def accept(text):
                        with self._lock:
                            if self.bus is bus and self._current():
                                callback(text)
                    return accept

                bus.subscribe(COMMAND, receive(self._command))
                bus.subscribe(RESET, receive(self._reset))
                bus.subscribe(RESTARTED, receive(self._confirm))
                self.check_ready()
                if not self._current():
                    raise Refused("the simulation page disconnected")
                self._emit(INFO, self.info)
                self._publish_state()
                self._thread = threading.Thread(target=bus.spin_forever, name="omo-simulation", daemon=True)
                self._thread.start()
            yield namespace
        except BaseException:
            self.disconnect()
            raise

    def request_reset(self, connection):
        with self._lock:
            self.check_ready()
            if (not self._current() or self._owner != connection or self._session is None
                    or self._stop or self._reset_done is not None):
                raise Refused("the current simulation cannot be reset now")
            self._ticket = secrets.token_hex(12)
            self.bus.publish(RESTART, self._ticket)
            self._reset_done = done = Future()
        try:
            done.result(timeout=self.timeout + 1)
        except FutureTimeout as error:
            raise Refused("the controller did not confirm the reset in time") from error

    def _confirm(self, ticket):
        if self._reset_done is not None and ticket == self._ticket:
            self._reset_done.set_result(None)
            self._reset_done = None

    def disconnect(self):
        with self._lock:
            node, bus, thread = self._node, self.bus, self._thread
            self._node = self.bus = self._thread = self._owner = None
            if self._reset_done is not None:
                self._reset_done.set_exception(Refused("the controller disconnected during reset"))
                self._reset_done = None
        if bus is not None:
            bus.close()
            if thread is not None and thread.ident is not None:
                thread.join()
            bus.dispose()
        if node is not None:
            node.destroy_node()
