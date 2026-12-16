# OMO controller wire fixture

`omo-controller.json` is an OMO-specific conformance fixture. It covers the
protocol v3 handshake, reset, state and a mixed control frame, and
`tests/omo/test_browser_contract.py` checks it against BotLab's
`src/domain/hil/golden/omo-controller.json` when a BotLab checkout carries that
golden. Shared BotLab processor and runtime fixtures live in botlab-python's
`tests/fixtures/` and are replayed by botlab-python's own test suite.
