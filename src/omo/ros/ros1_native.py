"""ROS 1 topics over roscpp. Keep service calls and Master discovery in Python."""

from __future__ import annotations

from importlib import import_module

from .native import NativeNode, Publisher
from .ros1 import Ros1Node
from .ros1_fields import message_schema
from .ros1_graph import Ros1Graph, check_master


def open_ros1_node(name):
    """Select the installed extension once. Never mask a broken installation."""
    try:
        api = import_module("omo._ros1_native")
    except ModuleNotFoundError as exc:
        if exc.name != "omo._ros1_native":
            raise
        return Ros1Node(name)
    return Ros1NativeNode(api, name)


class Ros1NativeNode(Ros1Graph, NativeNode):
    """Use the roscpp node's actual anonymous name for every graph check."""

    def __init__(self, api, name):
        check_master()
        self.api, self.name = api, name
        self.handle = api.open_node(name)
        self.full_name = api.name()
        Ros1Graph.__init__(self, self.full_name)
        self.callbacks = {}
        self._rpc = self._executor = None

    def now_ns(self):
        return self.api.now_ns()

    def check_message(self, kind):
        self.api.check_message(message_schema(kind))

    def _endpoint(self, write, message_type, topic, qos):
        return self.api.endpoint(self.handle, write, message_schema(message_type), topic,
                                 qos["depth"], qos.get("durability") == "transient_local")

    def bind_input(self, index, endpoint, publisher):
        durability = (endpoint["qos"] or {}).get("durability")
        latch = -1 if durability is None else int(durability == "transient_local")
        self.api.bind_input(self.handle, index, publisher, latch)

    def bind_writer(self, publisher: Publisher, receiver):
        self.api.bind_writer(self.handle, publisher.index, receiver)

    def watch_output(self, inputs, commands, publishers):
        revoke_writer = self.api.revoke_writer

        def revoke():
            for writer in publishers:
                revoke_writer(self.handle, writer.index)

        return self.watch(inputs, commands, on_error=revoke)

    def enable_services(self):
        # ROS 1 inspection uses a TCPROS probe. Create the rospy context only
        # when a physical session actually needs a service client.
        pass

    def create_client(self, service, topic):
        if self._rpc is None:
            self._rpc = Ros1Node(self.name + "_rpc")
        return self._rpc.create_client(service, topic)

    def destroy_node(self):
        self.close_graph()
        super().destroy_node()
