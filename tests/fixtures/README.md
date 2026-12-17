# OMO controller wire fixture

`omo-controller.json` is an OMO-specific conformance fixture. It covers the
protocol v3 handshake, reset, state and a mixed control frame, and
`tests/omo/test_browser_contract.py` checks it against BotLab's
`src/domain/hil/golden/omo-controller.json` when a BotLab checkout carries that
golden.

`processors.json` is a byte-for-byte copy of botlab-python's
`tests/fixtures/processors.json`, the 61 processor-level golden cases exported
from BotLab's TypeScript engine. `tests/omo/test_golden_replay.py` replays every
case through OMO's plan kernel registered with
`botlab.plan_kernel.register_plan_kernel`; the copy keeps that check runnable in
CI without a botlab-python source checkout.
