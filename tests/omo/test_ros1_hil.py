"""Optional end-to-end HIL bus test with a private Master and a separate host."""

import logging
import os
import subprocess
import sys
from dataclasses import replace

import pytest

from omo import transport
from omo.bus import COMMAND, RECEIPT, STATE
from omo.contract import ACTIVE, CONTROL, Receipt
from omo.remote import RemoteAdapter, ResetRequested
from omo.ros.managed import RosSimulation, controller_bus
from omo.ros.runtime import ros_node, ros_session
from tests.omo.test_local import Browser
from tests.omo.test_web_sim import BROWSER, FRAME, INITIAL
from tests.omo.test_wire import soon

_RUN = [sys.executable, "-m", "tests.omo.test_ros1_hil"]
_NEXT = replace(INITIAL, sequence=1, stamp=.02, session=FRAME.session, status=ACTIVE)
_SECOND = replace(FRAME, sequence=2, expires_at=.06)


def test_ros1_hil_loopback(tmp_path):
    pytest.importorskip("rosmaster.master")
    pytest.importorskip("rospy")
    pytest.importorskip("std_msgs.msg")
    env = {k: v for k, v in os.environ.items() if not k.startswith(("ROS_", "OMO_ROS_"))}
    env.update(ROS_VERSION="1", ROS_IP="127.0.0.1", ROS_HOME=str(tmp_path))
    subprocess.run(_RUN, check=True, env=env, timeout=30)


def _host(namespace):
    with ros_node("omo_host", managed_namespace=namespace, host=True) as node:
        bus = controller_bus(node, namespace, timeout=4)
        try:
            adapter = RemoteAdapter(bus, timeout_s=4)
            assert (adapter.info, adapter.state()) == (BROWSER, INITIAL)
            assert adapter.command(FRAME).accepted
            adapter.advance()
            assert adapter.state() == _NEXT
            assert adapter.command(_SECOND).accepted
            with pytest.raises(ResetRequested) as reset:
                adapter.advance()
            reset.value.confirm()
            # Do not unregister before the queued acknowledgement arrives.
            assert sys.stdin.buffer.read(1) == b"1"
        finally:
            bus.dispose()


def _run():
    page = Browser()
    web = RosSimulation(page, "/omo", timeout=4)
    received = []
    page.subscribe(COMMAND, received.append)
    page.handshake()
    try:
        with web.attach(page.connection) as namespace, subprocess.Popen([*_RUN, namespace], stdin=subprocess.PIPE) as host:
            try:
                soon(lambda: web._pending == FRAME)
                page.spin(.01)
                assert transport.decode_frame(received.pop()) == FRAME
                receipt = Receipt(True, 1, None, 0., "sim", 1, FRAME.session, CONTROL)
                page.publish(RECEIPT, transport.encode_receipt(receipt))
                page.publish(STATE, transport.encode_state(_NEXT))
                page.spin(.01)
                soon(lambda: web._pending == _SECOND)
                page.publish(RECEIPT, transport.encode_receipt(replace(receipt, sequence=2, stamp=.02)))
                page.spin(.01)
                web.request_reset(page.connection)
                host.stdin.write(b"1")
                host.stdin.flush()
                assert host.wait(timeout=6) == 0
            finally:
                if host.poll() is None:
                    host.kill()
    finally:
        web.disconnect()


def _gateway():
    from rosmaster.master import Master

    master = Master(port=0)
    master.start()
    try:
        assert master.uri.startswith("http://127.0.0.1:")
        os.environ.update(ROS_MASTER_URI=master.uri, ROS_HOSTNAME="device.invalid")
        with ros_session(managed=True):
            _run()
            _run()  # Same rospy node, new subscribers and a fresh namespace.
    finally:
        master.stop()


if __name__ == "__main__":
    if sys.argv[1:]:
        _host(sys.argv[1])
    else:
        # The embedded Master imports rosgraph before the OMO runtime starts.
        logging.getLogger("rosout")
        _gateway()
