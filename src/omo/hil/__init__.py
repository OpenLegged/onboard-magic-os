"""What the board adds to botlab-python's HIL agent, gateway and release store.

botlab-python provides the HIL v2 protocol, the model-service agent and the
device gateway. A board that runs whole controllers adds three things of its
own, all on top of that:

- :mod:`omo.hil.store`: the shared release root keeps controller deployments
  (``execution_kind=controller``, ``backend=omo``) beside model-service ones;
- :mod:`omo.hil.agent`: the ``pipe.open`` operation that hands a coordinator's
  connection to a byte pipe on the device, and the agent entry point that
  carries pipes (``python -m omo.hil.agent``);
- :mod:`omo.hil.gateway`: the SSH-authorized browser session
  (``/session/<device>``, one origin per device, revoked when the helper
  disconnects).
"""
