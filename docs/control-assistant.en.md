# BotLab Control CLI deployment runbook (for AI assistants)

> 中文版：[control-assistant.md](control-assistant.md)。两份内容同步维护，改其一必须改另一份。

This file is the **target document** of the BotLab web "CLI Control" panel prompt: the panel prompt
only needs one sentence pointing here. The reader is the AI assistant the user delegates to.
Following this file end to end brings up the "CLI → generic middleware → browser page" link.

**Goal**: connect the BotLab page the user already has open (editor or hosted page) to the local
generic middleware, then drive the robot simulation in the page via `botlab control` commands.

## 0. Link and prerequisites

- The user already has the browser page; the browser side **needs nothing installed**. The only
  local install is `onboard-magic-os` (providing the `botlab` CLI and the generic middleware).
- The middleware is **generic**: one command, `botlab control serve`, with no project code inside.
  The project's capability declarations (capabilities), action tables, and control experience are
  **reported by the page at pairing time**, and the middleware is built from those descriptors —
  so **checking out the controlled project's source is never needed**.
- The middleware is a WS server the browser dials into, so it must run on the user's own machine
  (or a machine the user can reach).
- Use the `--origin` supplied by the web prompt. Ask the user only if it is missing and you
  cannot determine it from the current page. Keep the scheme, host and port. Omit paths,
  query parameters and fragments.
- Project-bundled middleware (e.g. microduck's `python -m microduck_control serve`) is still
  supported: start it per that project's own instructions and the remaining steps are unchanged;
  this file defaults to the generic middleware.

## 1. Check the local environment

This workflow connects the computer's CLI to the browser simulation. It requires no board services
or local project files. The source installation builds the required OMO C++ kernel.
Use a computer with internet access, standard CPython 3.10+ with the GIL enabled, matching
development headers and a C++17 toolchain. On macOS and Linux, make sure `c++` is on `PATH`.
Start in an empty folder and open every subsequent terminal in that folder.

If this guide already created a `.venv` there, check the platform-specific `botlab control --help`
command below. Proceed to step 3 to reuse a working installation. For an update, stop the existing
service first and install in a fresh folder.

## 2. Install the CLI and middleware

Always install from the `main` branch of the [official OMO repository](https://github.com/OpenLegged/onboard-magic-os).
The `[serve]` extra includes aiohttp for the middleware. These commands use an isolated environment
without requiring activation, a checkout or a browser runtime archive.

**macOS or Linux**

```bash
python3 -m venv .venv
.venv/bin/python -m pip install "onboard-magic-os[serve] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
.venv/bin/botlab control --help
```

**Windows Developer PowerShell**

Install the MSVC C++17 build tools and matching CPython headers and import libraries (`libs`).
Open Visual Studio Developer PowerShell for your Python architecture and check that it can find `cl.exe`.

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install "onboard-magic-os[serve] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
.\.venv\Scripts\botlab.exe control --help
```

## 3. Start the middleware and pair

For the rest of this guide, replace `botlab` with `.venv/bin/botlab` on macOS and Linux or
`.\.venv\Scripts\botlab.exe` on Windows. The working directory identifies the service instance.
Use `--project` to point to that folder when running a command elsewhere.

1. In Terminal 1, replace the example origin with the one from the prompt and run
   `botlab control serve --port 8776 --origin "https://botlab.example.com"`.
   Leave the process running. The service listens on `127.0.0.1` by default, allows only
   explicitly listed origins and pairs with one browser runtime at a time.
2. In another terminal in the same folder, the assistant runs `botlab control connection --json`
   and **reports only the `websocket` address**. Never use options that display tokens.
3. Direct the user to Terminal 2 under **Manual install**. The user copies the command and
   personally runs `botlab control connection --show-token --json` in a private terminal in the
   same folder. They enter the WebSocket address and token directly in **CLI control** and click
   **Connect and enable external control**. Pairing alone does not move the simulated robot.

## 4. Verify

```bash
botlab control state --json
```

The link is ready when `connected` and `external_enabled` are both `true`, `run_state` is `running`,
and `ready` is `true`. `ready=false` usually means the page is hidden or the simulation is paused —
keep the pairing; commands work again once it resumes.

## 5. Control rules (after takeover)

1. Before controlling, pull the project experience and capability table (both reported by the page):
   `botlab control experience --json` and `botlab control capabilities --json`;
   experience records measured parameters (e.g. the minimum speed that triggers walking) and
   pitfalls; capabilities do not.
2. Per action: read `state` → send the command → `wait --id` until `terminal:true` → check the
   physical feedback, then send the next one.
3. A failed tool-output parse does not mean the command did not run: check `state`'s
   `active_command_id` first; only resend after confirming it was not accepted.
4. Send parameters within the ranges declared by `capabilities`; action aliases come from the page's
   declaration and are not built into the generic CLI; timed moves are not precise navigation —
   judge actual effect by position and pose feedback.
5. A network timeout only means the outcome is unknown: first `wait` on the original request, and
   if needed explicitly `retry` the same request-id; use a new ID for new motion decisions.
6. Exit codes: `0` request accepted (including `pending`), `2` request/connection error, `3` task
   failed/cancelled/expired.

## 6. Security rules

The assistant must never read the token or ask for the token or its output in chat. Keep the
actual token out of command lines, logs and commits. The middleware manages its temporary
pairing file. Do not read or copy it. Keep the request-receipts directory (default
`~/.local/state/botlab/control/receipts/`) at
0700/0600, do not copy receipts into project logs, and do not delete receipts to work around
conflicts.

## 7. Error discipline

Redact tokens from errors before diagnosing the cause. Avoid changing ports or reinstalling
without evidence. Quick reference of known pitfalls:

- browser panel cannot connect, middleware log shows origin rejected → missing `--origin`; add the page's origin per step 3;
- `state` shows `connected:false` → the user has not finished pairing in the panel; redo the step-3 handoff;
- `capabilities` / `experience` / command sending returns `no_project_paired` → the page has not paired and reported descriptors, or the page is too old to support dispatching; confirm the user is on a current page and reconnect;
- `serve` reports `missing_dependency` → check the virtual environment and `[serve]` dependencies in step 2;
- after a middleware restart, all old commands are rejected → the instance identity (instance_id) has changed; this is expected. Re-pair; do not replay old session / episode / request IDs;
- port-related errors → first check `lsof -nP -iTCP:8776` or PowerShell’s `Get-NetTCPConnection -LocalPort 8776` before changing ports.

Protocol and hosting background: [control-protocol.md](control-protocol.md) and
[control-hosting.md](control-hosting.md) (in Chinese).
