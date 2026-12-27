# OMO controller wire fixture

`omo-controller.json` is an OMO-specific conformance fixture. It covers the
protocol v3 handshake, reset, state and a mixed control frame, and
`tests/omo/test_browser_contract.py` checks it against BotLab's
`src/domain/hil/golden/omo-controller.json` when a BotLab checkout carries that
golden.

`processors.json` is a byte-for-byte copy of botlab-python's
`tests/fixtures/processors.json`. It contains the processor-level golden cases
exported from BotLab's TypeScript engine. `tests/omo/test_golden_replay.py` replays
every case through botlab-python's plan executor. The copy keeps that check
runnable in CI without a botlab-python source checkout.

`omo-direct-link.json` is the golden of the direct page link, byte for byte BotLab's
`src/domain/hil/golden/omo-direct-link.json`: the pairing, and five records a way whose
counts run on across the hand-over from the service to the controller process and back.
`tests/omo/test_wire_records.py` replays it here; BotLab's
`src/platform/boardChannel.test.ts` replays it there.
