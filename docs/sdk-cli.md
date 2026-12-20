# BotLab Python SDK and CLI

The BotLab Python SDK and command-line tools come from `botlab-python`, which OMO depends on
at a pinned Git commit. OMO adds its own `omo` CLI for simulation, deployment and robot I/O.
Declare robot projects with
`project()`, `Robot`, `Model`, `Sensor`, `Motion`, and `Scene` in
`controller.py`, express control logic as composable signals, and run them
in the browser with one command — MuJoCo WASM physics and ONNX Runtime Web
inference. Native CPython execution is available with `--native`.

Every OMO installation requires the C++ compute kernel (`omo._native`).
Installing from source builds and checks it locally. Use standard CPython 3.8+
with the GIL enabled, matching development headers and a C++17 toolchain.
With libstdc++ 9 or 10, the kernel uses CPython for floating-point conversions.
On Linux and macOS, put `c++` on `PATH`. On Windows, install the MSVC C++
build tools and CPython import libraries, then run the install from Visual Studio Developer PowerShell
with `cl.exe` on `PATH` for your Python architecture. A matching platform wheel
already includes the kernel. The ROS 1 and ROS 2 transport extensions are optional.

```bash
# In a clean Python 3.8+ virtual environment on the computer
python -m pip install \
  "onboard-magic-os @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip" \
  "botlab-python @ git+https://github.com/OpenLegged/botlab-python@dev-20261220"
# Prepare the matching browser runtime as described under Browser runtime.
cd my-robot-project
botlab run
```

`botlab run` serves the full BotLab editor with the project tree, Monaco,
Console, Watch, and Metrics panels. The browser executes the project with
MuJoCo WASM and ONNX Runtime Web. The CLI performs two steps.

1. Import `controller.py` and collect the project declarations, including
   resources, parameters, and runtime frequencies.
2. Start a local static server and open the browser. The Vite-style startup
   banner prints a clickable `Local` link; browser runs bind to `127.0.0.1`
   by default. Use `--host 0.0.0.0` for ordinary LAN access.

The editor opens at `/`. Its localized `index.html` includes the
`window.BOTLAB_LOCAL_PROJECT` flag, so it loads the current directory from
`/local-project.json` without adding parameters to the URL, then executes
`main.py` in the browser and compiles the `PolicyController` signal
expressions into a control plan. There is no embed player in a local run:
`/embed.html` answers 404 (preview a published package with
`botlab build --site`).

In the debug loop, edit the source and refresh the page — the editor rereads
the directory without restarting the command.

`botlab run --native` is the native flow instead: the CLI loads the project
and executes it in a CPython subprocess (native `mujoco` + `onnxruntime` +
NumPy), then opens the same editor straight in presentation mode. The page
drives the native process over a loopback display socket — parameter sliders,
Reset / Play / Stop, keyboard / gamepad / touch / drag input go upstream as
raw device state, state frames, metrics and the clock come back — so
interaction is the presentation mode's, not a read-only viewer.
`Ctrl+C` stops the run. Use `--no-browser` to skip auto-opening, or
`--headless` to run without a browser or HTTP server. In the native flow,
edits take effect by restarting the run: Recompile in the editor (the
header's more-actions menu, or ⌘↵) sends the editor's current text files —
unsaved Monaco buffers included — and the CLI spawns a fresh runner on them
(a scratch copy under `<project>/.botlab/` with the assets linked in; the
files on disk stay as they are) and the page follows its new socket. Assets
still come from disk: an asset imported in the editor but not on disk blocks
Run with a message. Once the project is applied the header's main button is
only Play / Pause, and refreshing the page rereads the declarations without
restarting the runner.

Use `--verbose` to show resources, plan size, and archive size. Use
`botlab build` when you need a `project.botlab.zip` to publish: the project
archive — the same `botlab-project` version 1 container the BotLab editor
saves and uploads, sources and assets with no compiled plan (the plan travels
only inside the `release.zip` a standalone site is built around).

The CLI is project-agnostic: it works with any BotLab project that follows the
two-file `main.py` + `controller.py` contract and contains no robot- or
policy-specific behavior.

## Hardware-in-the-loop

Follow the [two-step board setup](omo-assistant.en.md) to connect a paired
OMO device to BotLab. [Web HIL](hil.md) runs the complete controller on OMO
and steps physics in the browser. Check the project's startup and shutdown
steps before running it. These steps may affect a physical robot, including
publishing damping commands after the browser confirms a simulation stop.

The installer includes `cryptography>=42` with OMO's `runtime` extra and
configures one controller service. Connect over an SSH tunnel or use the
board's private IPv4 address and direct token for an [encrypted LAN or USB
connection](board-channel.md). Both methods share one device lock, projects
and permissions. Robot motion still requires ROS, fresh feedback, applicable
lifecycle approvals and confirmation. Stop and disconnect before switching.

After setup, run these commands on the board. If your shell cannot find
`omo`, use `~/.local/bin/omo` instead.

- `omo start --autostart` starts or reuses OMO and enables `omo-hil.target` and account-wide lingering. Check for `Boot autostart: yes`. OMO stays online after logout and starts at boot without running a project. Enabling lingering may use `sudo -n` for the installing UID. See [troubleshooting](omo-assistant.en.md#4-troubleshooting) if this needs administrator approval.
- `omo start` starts the service if needed and lists the device ID and candidate addresses. It preserves the current boot settings.
- `omo status` shows the service state, linger and boot settings, device ID and addresses without starting the service.
- Only `omo token` displays the existing direct token: `botworld` unless the installer's `--token` named another. It leaves the service state unchanged.

The installer supplies `--direct-token-file` to `omo serve --device ID`.
Without that file option, a standalone paired gateway listens on loopback
only. No OMO service takes a browser's token in plain text any more.

## Project structure

```text
my-robot-project/
├── main.py                 # Fixed four-line entry point
├── controller.py           # Project declarations and control expressions
├── config/                 # Controller settings, presets and optional device profile
│   ├── runtime.yaml        # name, control_hz, physics_hz
│   ├── sim2real.yaml       # Optional device profile for OMO and recorded measurements
│   ├── parameters.yaml     # tunable parameters (label/default/range/step/unit)
│   ├── keyboard.yaml       # keyboard bindings (gamepad.yaml optional)
│   ├── watch.yaml          # Watch panel curves    ┐ fed via project(panels={...})
│   ├── metrics.yaml        # Metrics panel readouts ┘
│   ├── control.yaml        # optional control_profile for external control
│   ├── observation.yaml    # optional scene-body observation profile (bodies: [...])
│   └── robot.preset.yaml   # Joint order, PD gains, initial state, and calibration
│                            # (one <device>.preset.yaml per calibrated resource)
└── assets/                 # Project-relative MJCF (+ meshes), ONNX, and scene XML
```

See [the project setup guide](project-setup.md) for the step-by-step scaffold:
write the skeleton, drop assets, calibrate presets, declare resources, then the
three-section `create_controller` (observation → policy → output). Existing
root-level presets such as `q1.preset.yaml` remain supported. Use the same
project-relative path in `Robot(..., preset=...)` and `robot.preset` when sharing
a preset with the device profile.

`main.py` must use the standard four-line entry point required by compiled
controller releases:

```python
from botlab import Simulation
from controller import create_controller

sim = Simulation.from_project()
sim.run(create_controller(sim))
```

Write observations, models, and outputs in `controller.py` with the same
general-purpose components used by the browser editor. The same source runs in
both environments:

```python
from botlab import Model, PolicyController, Robot, concat, project

project("My Robot", control_hz=50, physics_hz=200)
robot = Robot("assets/robot/scene.xml", preset="config/robot.preset.yaml")
actor = Model("assets/models/policy.onnx")


def create_controller(sim):
    observation = concat([
        robot.projected_gravity(),
        robot.joint_position(default=robot.default_angles),
    ])
    action = actor(observation).action()
    target = robot.default_angles + robot.action_scale * action[robot.motor_order]
    return PolicyController(robot, target=target)
```

See the BotLab repository's `docs/api/` directory for the complete API
contract, including signal expressions, `policy_bank`, state machines, and
resource preset fields.

Declaration data (runtime settings, parameters, IO bindings, sensor configs,
control profiles) may live in `config/*.yaml` files referenced from
`controller.py` through `read_config("config/<name>.yaml")` — the file is the
declaration data, the source is structure and wiring. The CLI collects them
recursively into the release `files` (same path rules as the browser editor,
so `botlab build` and a browser publish produce identical project digests):

```python
from botlab import Model, PolicyController, Robot, concat, project, read_config

runtime = read_config("config/runtime.yaml")
project(
    runtime["name"],
    control_hz=runtime["control_hz"],
    physics_hz=runtime["physics_hz"],
)
```

Declare Watch and Metrics panel settings through the same entry point:

```python
project(
    "My Robot",
    panels={
        "watch": read_config("config/curves.yaml"),
        "metrics": read_config("config/readouts.yaml"),
    },
)
```

The `watch` and `metrics` keys assign each file's role; filenames carry no
special meaning. Panel data is validated at declaration time and preserved
in the project manifest and project archive. Native and headless runs retain
that metadata without adding Python callbacks or changing the control plan.

Declare the scene bodies whose world truth privileged external observers read
right after `project()`:

```python
from botlab import declare_observation, observation_profile, read_config

declare_observation(observation_profile(**read_config("config/observation.yaml")))
```

`config/observation.yaml` is `bodies: [soccer_ball]` (1–16 unique names; the
final MuJoCo body names in the composed scene). The profile is validated at
declaration time and carried in the manifest (`observation`): the browser
runtime checks the names against its composed scene and publishes
`world_bodies` to privileged observers only (`null` for everyone else), and
`botlab control` passes that section through untouched. The native runner
(`--native`) composes robots only and never merges `Scene` MJCF, so it checks
the names against its model at startup and fails with the browser's message
when a declared body is missing.
`panels={}` explicitly selects the built-in panel defaults. Omit `panels` to
leave older project manifests unchanged; the browser editor retains its legacy
fixed-filename behavior for those projects. Explicit declarations never merge
with unused legacy files. Use a browser runtime that supports `project(panels=...)`.

## Commands

| Command | Description |
| --- | --- |
| `botlab run [DIR]` | Run in the browser: serve the complete editor (the platform web UI) from live sources; the browser executes the project and edits land on reload. Requires the installed browser runtime (see [Browser runtime](#browser-runtime)). `--native` executes locally instead (local MuJoCo + ONNX Runtime), driven from the editor's presentation mode. Neither writes a zip. Supports `--verbose`, `--no-browser`, `--host`, and `--port`. |
| `botlab build [DIR]` | Write `project.botlab.zip` to the project directory or a path selected with `--out`: the project archive (`botlab-project` version 1, the same container the BotLab editor saves and uploads — sources and assets, no compiled plan) for the editor's workspace import. `--site <dir>` additionally assembles a self-contained static site around the site's own `release.zip` (see below). |
| `botlab validate [DIR]` | Collect declarations, compile the plan, and build the archive in memory without starting a server. |
| `botlab run [DIR] --headless` | Native headless run without the viewer server. Supports custom Python controllers and requires the `runtime` extra. |
| `botlab ui sync --botlab <path>` | Cache the browser runtime built from a BotLab checkout's `dist/` for local development (the same archive `ui export` writes and `ui fetch --archive` installs). |
| `botlab ui fetch` | Install the browser runtime built by the BotLab frontend: `--archive <file>` imports an offline archive, `--url <url>` downloads from a mirror (or set `BOTLAB_RUNTIME_URL`). |
| `botlab ui export --botlab <path> --out <file.zip>` | Export the separate version-matched browser runtime distribution from a BotLab build. |
| `botlab ui status` | Show the browser runtime cache location and whether this version's runtime is installed. |
| `botlab docs` | Print where the bundled docs (project setup guide, component reference, decision table, error guide) live in this install. |

Resource names are identities: `Sensor(robot, name="Depth")` refers to the
robot's declared ID even when `Robot(..., name="G1")` has a separate MJCF path.
The CLI validates that reference without treating `G1` as a file.

For MJCF robot and scene resources, validation collects XML includes and file
assets (including compiler `meshdir`, `texturedir`, and `assetdir`) into the
release asset inventory. Relative dependencies may live in sibling directories
inside the project; missing files, cycles and dependencies escaping the project
are reported before packaging. Native model transforms preserve that dependency
layout, so terrain meshes do not need to be copied beneath the robot directory.

## Standalone site (`botlab build --site <dir>`)

`botlab build --site docs/demo` writes a directory you can push to any static
host — GitHub Pages included — around the `release.zip` the embed player
fetches: the project archive (`project.botlab.zip`, exactly as `botlab build`
writes it) plus its `compiled.json` as a root entry — the only place the
compiled plan is written:

```text
docs/demo/
├── index.html        ← the embed runtime entry, renamed
├── assets/, wasm/    ← the runtime closure scanned from the installed browser runtime
└── release.zip       ← fetched by the page itself: project.botlab.zip + compiled.json
```

Every runtime URL is page-relative, so the site works from a sub-path such as
`user.github.io/<repo>/` and needs no special response headers (the embed
runtime is single-threaded). Visitors can drag the robot, drive it with the
keyboard, and switch policies without installing anything.

The site is assembled from the release alone, verified the way the embed
player verifies it on load (container format, compiled plan, sources); nothing
is copied from the project directory. Optional engine builds the release never
selects — the multi-threaded MuJoCo, ONNX Runtime variants for other providers
— are dropped according to the browser runtime's `runtime-variants.json`, so
the result matches BotLab's own `scripts/build-embed.mjs` byte for byte. The
output directory must not exist yet. Keep it outside the project directory, or
delete it before the next build: the next build walks the folder again and
refuses the site's binaries (nothing outside `assets/` may be non-text).

The project must be self-contained: every resource lives under `assets/` in
the project directory, and Python sources, presets and config stay outside
it. A project whose controller needs a live Python runtime
(`Signal.action(modify=...)` or a custom `Controller.step()`) has no compiled
plan, hence no `release.zip`: `botlab build` still writes its project archive
(for workspace import), but `--site` refuses it with a hint before anything
is written.

## Native local runtime

Plain `botlab run` executes the simulation in the browser (MuJoCo WASM +
ONNX Runtime Web). With `--native`, everything runs natively in a CPython
process: native `mujoco` physics, `onnxruntime` inference, and NumPy signal
math. `botlab run --native` serves the cached editor runtime and opens it in
presentation mode; `--headless` runs without a browser or HTTP server (CI,
smoke tests, no runtime archive needed).

```bash
# In a clean Python 3.8+ virtual environment on the computer
python -m pip install \
  "onboard-magic-os[runtime] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip" \
  "botlab-python[runtime] @ git+https://github.com/OpenLegged/botlab-python@dev-20261220"
BOTLAB_STEPS=500 botlab run my-robot-project --headless
```

- `BOTLAB_STEPS=<n>` caps the run at `n` control steps and prints the
  completed count to stderr; without it the loop runs until interrupted.
- Robot/scene sources resolve against the project directory first, then the
  shared assets root (`../..`), so BotLab templates that reference
  `models/...` trees run as-is.
- Resource presets are project-local `*.preset.yaml` files (the built-in
  named-preset registry was removed; see `docs/local-python-runtime.md` in the BotLab repository).
- Headless depth/RGB cameras need a working EGL driver: start with
  `MUJOCO_GL=egl`. GPU inference needs `onnxruntime-gpu` matching your local
  CUDA/cuDNN; CPU works out of the box.
- Without the `runtime` extra the CLI still compiles and packages projects;
  `botlab run --native` and `--headless` fail up front listing the missing
  packages and the install command — plain `botlab run` keeps working, since
  the browser brings its own runtimes.
- `botlab run --native` installs the live session before `main.py` executes,
  so it runs the same projects as `botlab build` (compiled `PolicyController`
  plans and `Signal.action(modify=...)` hooks) and custom `Controller.step()`
  classes alike.

`botlab run --native` opens a loopback-only WebSocket and prints a token URL
like `ws://127.0.0.1:<port>/display/<token>`; the editor receives it through
`window.BOTLAB_NATIVE_DISPLAY = { ws, token }` baked into `index.html` (`ws`
is `null` when the page is served before the runner is up; the page then asks
`GET native/display` until it has a socket). Downstream: metadata,
little-endian float32 `[time, *qpos, *qvel]` frames each followed by the
runner's `actuatorForces`, metrics / diagnostics, runner `state` / `stats`,
`ack`s, and the one-time facts replayed to every new page (the project's
command nodes, claimed keys, current command readback). Upstream:
`parameter`, `reset`, `play`, `keys`, `gamepad`, `touch`, `drag`, `place`
commands. The runner owns the clock (it holds until the browser plays and
paces the control rate); the socket validates browser origins, limits frame
sizes, and closes on any other message. The wire format is pinned by
botlab-python's `tests/fixtures/display-protocol.json`, mirrored from BotLab.
The page forwards raw device state; the runner computes each command node's
vector (`botlab._runtime._command_input`, a mirror of the browser's keyboard /
gamepad / observation pipeline), pinned step by step by botlab-python's
`tests/fixtures/command-input.json`, which both repositories replay.

The process belongs to the CLI: `_native.py`'s `NativeRunner` supervises the
runner subprocess (it is up once it prints `display ready: ws://…` to
stderr); the first child runs the project directory itself, `restart(files)`
replaces it on the editor's text files — written into a scratch directory
under `<project>/.botlab/` with the assets hard-linked in, discarded with
the child — and `Simulation.write_result` output still lands in the real
directory (`BOTLAB_RESULTS_DIR`). Every exit of the CLI stops the runner —
`Ctrl+C`, `kill` (SIGTERM is handled like `Ctrl+C`), or an error — and a
runner whose CLI dies without the chance exits on its own once it notices
the parent is gone. On Windows the runner is terminated rather than
interrupted (a child cannot be sent SIGINT there), and it does not notice
a CLI that is ended outright.
Two loopback-only HTTP endpoints exist under `--native`
for the editor's Run: `GET native/display` answers the current `{ws}` (`null`
while the runner is starting), `POST native/run` takes the page's text files
as `{"files": {path: text}}`, restarts the runner on them and answers the
new `{ws}`; both require the session token as `X-Botlab-Native-Token` and
409 while a start or restart is in flight, 400 for a body that is not the
editor's file set, 500 `{error, exitCode, log}` when the subprocess fails to
come up (the editor shows the reason and the stderr tail).

## Documentation

- [Project setup guide](project-setup.md)
  — scaffold a runnable project from scratch: skeleton, assets, presets,
  declarations, three-section controller, config split, and the validate/run
  loop.
- [Component reference](component-reference.md)
  — all public SDK symbols and their contracts.
- [Decision table](decision-table.md)
  — requirement-to-component mapping, code ownership rules, and common
  mistakes.
- [Error guide](error-guide.md)
  — error messages, causes, and fixes.
- [ONNX export guide](onnx-export.md)
  — exporting policy networks to the single-file ONNX the browser runtime loads.
- The same documents ship inside the botlab-python wheel as `botlab/docs/`,
  so local AI coding agents can read them straight after `pip install`;
  `botlab docs` prints where they are. OMO's own documentation ships in the
  `onboard-magic-os` wheel as `omo/docs/`.
- The BotLab repository's `docs/api/` and `docs/examples/` directories contain
  the complete API semantics and tutorials.

`botlab run` binds to `127.0.0.1` on a random available port by default. The
server sends `Cross-Origin-Opener-Policy` and `Cross-Origin-Embedder-Policy`
headers because MuJoCo and ONNX Runtime Web require `SharedArrayBuffer`. A
proxy or reverse proxy must preserve these headers. Successful static asset
requests are intentionally omitted from the access log; HTTP errors remain
visible.

## Browser runtime

The wheel includes OMO, the Python SDK, the native runner and docs.
Use the version printed by `botlab --version` to select a browser archive.
`omo --version` identifies the OMO distribution independently. The editor is a separate, version-matched browser runtime archive
(the BotLab frontend build with its MuJoCo / ONNX Runtime Web WASM), built and
distributed by the BotLab frontend: the CLI never ships it and does not
download it unless a mirror is configured. Every command that opens the editor
needs it — `run` (the browser debug loop, with or without a HIL target),
`run --native` (the same editor in presentation mode, driving the native
process) and `build --site`; `validate`, `--headless` and plain `build` never
fetch it. Install it from a BotLab checkout or from an archive the frontend
team produced:

```bash
botlab ui sync --botlab ../BotLab
botlab ui fetch --archive botlab-browser-runtime-<version>.zip
```

The installed archive is verified against its manifest and file hashes and then
cached for offline use. Missing, version-mismatched, or corrupt runtimes stop
the command and name what to install; execution never silently switches to
another runtime. The generated static site includes the needed WASM so visitors
need no Python installation and make no runtime download through the CLI.

`botlab ui fetch --url <url>` accepts an explicit mirror, and
`BOTLAB_RUNTIME_URL` sets the default download mirror for a team that hosts one.
The default cache is `${XDG_CACHE_HOME:-~/.cache}/botlab/browser/<version>`;
`BOTLAB_RUNTIME_CACHE_DIR` overrides the browser cache root. The runtime stays
outside the installed Python package; `botlab ui status` shows whether this
version's runtime is installed.

To build both distributions from the source checkouts:

```bash
# In BotLab, with the Node version from .nvmrc:
npm ci
npm run build
# In this OMO checkout:
botlab ui export --botlab ../BotLab --out tmp/botlab-browser-runtime-<version>.zip
uv build --wheel --out-dir tmp/core-wheel
```

The exported runtime archive is the frontend distribution named
`botlab-browser-runtime-<version>.zip`: the BotLab frontend publishes it and
OMO consumes it (`ui sync`, `ui fetch --archive`, or a
configured mirror URL). Runtime archives exclude built-in demo apps, templates,
and shared models; project assets continue to be served from `/project/`.
`botlab build --site` trims the site with the cached runtime's
`runtime-variants.json`, so the runtime must come from a BotLab build that
ships `runtime-variants.json`; run `ui sync` or `ui fetch` again after
upgrading BotLab.

## Runtime model

The browser embed runtime reads `./release.zip`: the project archive
(`project.botlab.zip`, a `botlab-project` version 1 container — the one format
the BotLab editor saves and uploads) plus its `compiled.json` as a root entry.
A standalone site serves the same shape under that URL; the package
`botlab build` writes is the archive alone.

```text
project.botlab.zip                          release.zip (site only)
├── botlab.project.json  ← format, version, files, assets, assetBase, assetPaths
├── <text files>         ← main.py, controller.py, presets, config/*.yaml, helper packages, README/LICENSE, .gitignore
└── assets/**            ← every binary resource at its project-relative path
                                            + compiled.json  ← { manifest, compiledController } — the project manifest and the compiled controller plan
```

The archive holds the project's text files as plain entries and every file of
the `assets/` tree: the declared resources, each listed once under its
resource (`resourceId`, `source`, `path`, `name`, `mimeType`, `role`), plus
every other file — the MJCF files they include, an undeclared model, a note —
listed the way the editor lists the folder it opens: a `workspace-asset-…` id,
`source === path`, the `mesh` role.
Project text is whatever the editor treats as text: files with a text
extension, plus extensionless and dot-leading names (`LICENSE`, `NOTICE`,
`.gitignore`, `.env`) whose bytes must be NUL-free UTF-8. A file outside
`assets/` that is not project text is refused with a hint to keep it under
`assets/` — the rule the editor applies when a folder is opened, so nothing is
dropped silently. OS junk (`.DS_Store`, `._*` AppleDouble, `Thumbs.db`,
`desktop.ini`) is skipped by name, as are, wherever they appear, the
directories the editor skips (`.git`, `.hg`, `.svn`, `.botlab`, `__MACOSX`,
`__pycache__`, `node_modules`, `tmp`, `.venv`) and the root-level files the
tools leave behind (`release.zip`, `*.botlab.zip`, the unpacked
`compiled.json` / `botlab.project.json`, MuJoCo's `MUJOCO_LOG.TXT` from a
native run, a template's gallery `manifest.json`).
Other dot directories such as `.github/` are project text like any other.
`compiled.json` pins the plan to these exact
sources — `compiledController.projectDigest` covers the manifest plus every
text file — so a release edited after compiling is rejected instead of run.
`compiled.json` is a derived root entry of the release, never a source file:
the project directory walker skips it, so unpacking a `release.zip` and
building again yields the same files, digest and package. Both zips are
deterministic: the same project snapshot yields the same bytes.

`botlab.identity.json` (`{"id": "<uuid>"}`) is the project's identity and is
ordinary project text. The editor mints it when it installs a workspace and
every package it saves carries it, so `botlab run` and `botlab build` mint it
into the project folder the same way — once, before the project is loaded —
and two builds of one project yield the same bytes. `botlab validate` never
writes it; `botlab run --headless` does not need it.

A release with a compiled controller does not need Pyodide in the browser. The
TypeScript simulation engine—MuJoCo worker plus ONNX Runtime Web—executes the
plan on every control frame without crossing into Python.

Current constraints:

- `main.py` must use the standard four-line entry point.
- `Signal.action(modify=...)` callbacks and custom `Controller.step()`
  implementations need a live Python runtime: the browser debug loop
  (`botlab run`) runs them in Pyodide and `botlab run --native` / `--headless`
  runs them locally. The project has no compiled plan, so there is no
  `release.zip` for it: `botlab build` writes its project archive all the same
  (it imports into the editor), while `botlab build --site` refuses it with a
  hint.
- Legacy projects with a non-empty `botlab.yaml` are not supported by the CLI;
  Python declarations are the only CLI entry point.
- Project assets must use project-relative paths, live under `assets/` and
  exist in the project directory; any other file outside `assets/` must be
  project text. (`botlab run --headless` additionally resolves the shared
  assets root, but `botlab build`/`validate` still require self-contained
  projects.)

## Saved runtime results

Inside an active controller step, `sim.write_result("results/run.1/output.json", value)`
saves JSON output in the project directory. Safe numeric or dotted result directories
are supported. The local editor exposes these files as project text and keeps them
when saving the workspace. `botlab build` and the project digest exclude files only
when both the `results/` JSON path and the `botlab.runtime-result` version 1 envelope
match; ordinary or malformed JSON remains a project input. Updating a generated
result therefore does not change the compiled project or add it to the archive.

## Development

Run development and wheel verification commands from the OMO repository root.

```bash
uv sync --locked --extra dev
uv run --no-sync pytest
```

The editable install compiles and verifies the kernel. After editing C++ sources,
rebuild with `uv run --no-sync python -m omo._build_native` and restart the process.
The `dev` extra includes the `runtime` dependencies (mujoco, onnxruntime, numpy,
websockets) for the native runtime tests.

Editable installs ship no UI either. Build the full frontend with
`npm run build` in BotLab, then run `botlab ui sync --botlab <BotLab checkout>`
to cache the runtime. Only commands that open the editor or export a site
acquire it.

The `botlab` package (SDK, native runtime, HIL Agent/Gateway and the
`botlab`/`botlab-agent`/`botlab-hil-gateway` commands) is maintained in
[botlab-python](https://github.com/OpenLegged/botlab-python). OMO no longer
mirrors the SDK or runs a sync script; `src/omo` is the only package source in
this repository and imports botlab-python's public interfaces. Send SDK and
runtime changes to botlab-python first, then update OMO's pinned tag:
`pyproject.toml`, `BOTLAB_TAG`/`BOTLAB_COMMIT`/`BOTLAB_VERSION`/`BOTLAB_SOURCE_SHA256`
in `src/omo/_pin.py`, and `uv.lock`. The full bump procedure is in
[installation and release](install-release.md#升级-botlab-python-版本).

## Candidate wheel acceptance

Before uploading a release, verify the **exact wheel to be uploaded** together
with the separate browser runtime archive it serves and that website assembly
trims with (candidate acceptance requires `--browser-runtime`). From this
checkout, with `uv` on PATH, set `WHEEL` to a single candidate built for the
test interpreter and `RUNTIME` to the matching browser runtime archive.

```bash
python scripts/verify_wheel.py "$WHEEL" \
  --browser-runtime "$RUNTIME" \
  --out tmp/wheel-acceptance
```

The default `uv build --wheel` output includes a freshly built kernel and
carries Python, ABI and platform tags. For [cross-platform board bundles](install-release.md#手动准备离线包进阶),
`OMO_BOARD_BUNDLE=1 uv build --wheel` creates an intermediate `py3-none-any` wheel
containing kernel sources. The board installer compiles the kernel on the target.
Installing this intermediate wheel with pip alone leaves OMO without a usable kernel.

The verifier checks the pinned botlab-python sources and the OMO kernel in a new environment. Use `--botlab-wheel` to supply the matching local package.

Use a new output directory for each run. The verifier installs the candidate
with `[runtime]` into a fresh, isolated venv. For a board bundle, it compiles
the kernel in that environment. For either wheel, it loads the kernel, checks
the installed docs, the absence of any UI snapshot and all four command entry
points, then runs `omo sim`, `botlab docs`, `ui status`, `validate`, a bounded
native `run --headless` simulation and `build`.

Candidate mode additionally imports the browser archive, exercises
`run --native --no-browser --port 0` and runs `build --site`. The test checks
that the server serves the editor, `embed.html` returns 404 and Ctrl+C stops
the runner with exit code 130. On Windows it ends the process tree and checks
that the runner socket closed. The test generates a self-contained project
with local MJCF. It leaves the input wheel unchanged and uploads nothing.

`report.json` records the input wheel and runtime archive SHA-256, each
command's exit code and the site
directory; command output is saved as separate logs. `validate`, the headless
run and `build` must leave the isolated browser cache absent; candidate mode
imports the runtime before the native run and the site assembly. Browser
acceptance is a separate required step: serve `site/` using an ordinary static
server, open it at a nested URL without isolation headers, and verify the robot
runs and can be dragged. The script deliberately records `browser_verified: false`.

CI runs the verifier with `--source-wheel` for both a platform wheel built from
the source distribution and the portable board bundle. These checks cover
kernel loading, docs, CLI, compilation, OMO simulation and headless MuJoCo.
Candidate acceptance also requires the browser archive, interactive editor
and site checks.
