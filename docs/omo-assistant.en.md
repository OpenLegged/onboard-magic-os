# OMO usage guide (for AI assistants)

[中文](omo-assistant.md)

> This is the document that the AI prompt in BotLab's setup guide points to: the prompt is one sentence, and everything else is written here. The reader is an AI assistant the user has delegated the task to. Following this guide installs OMO on a board and connects BotLab; it then covers deploying projects, web HIL and robot debugging. Each topic in depth is linked under Further reading.

OMO deploys BotLab projects to a Linux board and runs their controller, control plan and models there. Once the board is installed you can deploy projects only, run web HIL, or debug the real robot through the project's `config/sim2real.yaml`.

## What an AI assistant must do

Use only the SSH target supplied by the user. Never guess an ID or origin, or read credential files. Installation and pairing require no project execution or lifecycle approval.

- **Before installing**: ask in one message for any missing username or address and whether the user wants a custom device ID. Skip choices the user has already made.
- **ROS environment**: when the board has ROS, add `--ros-setup <absolute path>` to the install command with the ROS environment script the robot's software actually uses (the vendor workspace's `setup.bash`); the installer never looks for it. You can find the path in the environment of the vendor's ROS node processes on the board (`CMAKE_PREFIX_PATH`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`); whether to confirm it with the user is your call. Without it the installed OMO serves web HIL only, and installing again with `--ros-setup` adds ROS. On an upgrade, omitting `--ros-setup` keeps the recorded path. Never change an `OMO_ROS_SETUP` the user session already provides. See ROS environment in step 1.
- **After installing**: return the actual device ID and connection instructions.
- **SSH tunnel**: return the WebSocket URL and the complete SSH command. Use the actual web origin from the BotLab prompt. Accept only HTTPS or loopback HTTP origins, including just the scheme, host and nondefault port. If the origin is missing or invalid, direct the user to copy the second command from the web page.
- **Direct (LAN / USB)**: you can check the device ID and addresses with `omo status`. Have the user run `omo token` in a private interactive terminal on the board and enter the token in BotLab. Never run that command or read or forward the token yourself.

## Before you start

**Install once, then connect over SSH or directly over LAN or USB networking.** The computer running BotLab downloads the packages and transfers them over SSH. The board needs no internet access. You can start without OMO or a source checkout on the computer. Replace `user@board.local` in every command with the board's SSH username and hostname or IPv4 address. Omit passwords and port numbers.

- The computer needs Python 3.8+, pip, ssh and scp. The commands use curl on macOS and Linux, or PowerShell and `py -3` on Windows.
- The board needs SSH access, x86_64 or aarch64 Linux, glibc 2.17+, standard CPython 3.8+ with the GIL enabled, venv and systemd user services.
- Install a C++17 compiler (`c++`), its standard library and matching CPython development headers (`Python.h`) **on the board** before starting. With libstdc++ 9 or 10, the [compute kernel](install-release.md#执行内核) uses CPython for floating-point conversions. The computer needs no compiler for this workflow.
- The installer checks for glibc 2.17 or later. Individual wheels may require a newer version. The Python 3.8 offline download was verified with ARM64 platform tags for glibc 2.31.

Use matching versions of OMO and BotLab. The updated setup guide offers both connection methods in step 2. Skip ahead to step 2 if the matching version is already installed.

## 1. Install OMO on the board

When BotLab links to this guide at a revision (a tag or a 40-character commit SHA), use that revision for both downloads. Substitute it for `main` in the API and raw URLs below and append `--revision <revision>` to the installer command, using the same revision.

Open a terminal in an **empty directory on your computer** and copy the entire block for your operating system. The first install generates a device ID starting with `omo-` followed by 16 random hexadecimal characters. For a custom ID, add `--device ID` after `user@board.local` on the line that runs Python. Use 1–64 ASCII letters, digits, underscores or hyphens. The ID cannot start with `-`. Upgrades keep the original ID and reject a conflicting ID. When the board has ROS, also add `--ros-setup /absolute/path/setup.bash` on that line: the ROS environment script the robot's software actually uses, see ROS environment below.

The command tries the GitHub Contents API first. If that download fails or times out, it tries the raw URL. A successful download runs the installer once.

**macOS or Linux**

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local
```

**Windows PowerShell**

```powershell
& {
  $params = @{ UseBasicParsing=$true; TimeoutSec=30; OutFile='install_board.py'; ErrorAction='Stop' }
  try { Invoke-WebRequest @params -Headers @{ Accept='application/vnd.github.raw+json' } -Uri 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' }
  catch { Invoke-WebRequest @params -Uri 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py' }
  py -3 install_board.py user@board.local
}
```

The installer checks the board over SSH, downloads the selected revision (default `main`) of the [official OMO repository](https://github.com/OpenLegged/onboard-magic-os) and the runtime dependencies (including `cryptography`) on your computer, then transfers them to the board for offline installation. The board builds and verifies the required C++ compute kernel before the installer configures the device and systemd user units. The ROS 1 and ROS 2 transport extensions are optional. A fresh install leaves the services stopped and login autostart disabled. Upgrades preserve existing autostart settings and ask you to stop active services before replacing them. Continue when you see `OMO installed`.

**ROS environment** When the board has ROS, the installation names the ROS environment script the robot's own software uses: the vendor workspace's `setup.bash`. The installer never looks for it, so add `--ros-setup /absolute/path/setup.bash` to the install command. Robot debugging loads the vendor messages through this script. Confirm the path with the robot's vendor or on site, or read the environment of the vendor's ROS node processes on the board (`CMAKE_PREFIX_PATH`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`): the `setup.bash` in a workspace's result space is the one. Without `/opt/ros` and without these variables on the vendor's processes, the board has no ROS and the option is not needed. `/opt/ros/<distro>/setup.bash` alone is not enough; it carries no vendor messages. Web HIL needs no ROS.

The installer first tries that script: when ROS does not load from it, the installation stops and the board is left as it was. Otherwise the path is recorded in `~/.omo/runtime/ros.env` and upgrades keep it, so it need not be passed again. Without the option and without a record, the installed OMO serves web HIL only; robot debugging then reports that it cannot load a message type, and installing again with `--ros-setup` fixes that. When the user session already sets `OMO_ROS_SETUP` for services (for example through `~/.config/environment.d`), the installer leaves it alone. Run `omo status` on the board to see the recorded environment.

The installer links `~/.local/bin/omo` to `~/.omo/runtime/current/bin/omo` on the board and leaves your shell configuration unchanged. Use `omo` in a new login session. If your shell cannot find it, use the full path, for example `~/.local/bin/omo status`, or run `export PATH="$HOME/.local/bin:$PATH"` in the current terminal.

## 2. Choose a connection

Open **Hardware → Add device → Setup guide**. Both methods start the same service if needed and reuse it if running. Neither command changes autostart settings or launches a project.

### SSH tunnel

Enter the board's SSH address under manual setup. **Copy the second command**, run it in a terminal on your computer and keep it open. The guide automatically fills in `--origin` for the current website. This example uses `https://botlab.enkeebot.com`.

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

The command sets up SSH forwarding. The board waits for the gateway to be ready before authorizing the website. No direct token is needed.

Check that the `BotLab` origin in the terminal matches the current page. Return to **Add device** and enter only the `Device ID` and `Gateway` shown in the terminal. The default gateway is `ws://127.0.0.1:50060`. Save and click **Connect**. While this SSH session stays open, you can reconnect after refreshing the same website.

### Direct (LAN / USB)

Run this command on the board to start OMO if needed and see the device ID and candidate addresses. Running it again reuses the active service. Skip this command if OMO is already running and you have the connection details.

```bash
omo start
```

To check the service status, device ID, addresses and recorded ROS environment without starting OMO, run `omo status`. Neither `omo start` nor `omo status` displays the token.

1. Under `Direct gateway candidates`, choose a private IPv4 address reachable from your computer, such as `ws://192.168.1.20:50060`. USB must provide a network interface. OMO automatically picks up new network addresses while running.
2. In a **private interactive terminal on the board**, run `omo token`. It shows the device ID and existing direct token without starting the service. In **Add device**, enter the `Device ID`, the selected WS address and the full `Direct token` starting with `omo1.`. Save and click **Connect**. Allow local network access when prompted. You need no SSH tunnel or Linux password. The page keeps the token in memory. Enter it again after reloading.
3. Use the token only on a trusted BotLab page with the [new direct connection](board-channel.md). BotLab and OMO authenticate and encrypt control messages at the application layer over `ws://`. They do not use WSS or send the token. Older clients may send credentials in plain text. Keep the token out of legacy connections, chats, logs and AI tools.

## 3. After connecting

Both connections share one device ID, the projects and run history in `~/botlab`, project approvals and an exclusive device lock. Before switching, stop the task, wait for confirmation and disconnect the active client.

**HIL can move a physical robot.** The board runs the project's `lifecycle.on_start` and `on_stop` steps in the listed order. A damping step requires physical output checks, even in HIL. After normal completion or an explicit stop, the board sends damping commands to the robot only once simulation stop is confirmed.

**Review the stop steps when upgrading a project that controls hardware.** OMO follows `lifecycle.on_stop` and no longer calls `io.services.stop` automatically. If the driver needs an explicit disable command, include it in `on_stop`. A successful command alone cannot confirm that the robot has stopped moving.

- **Deploy only** — Under **Deployed projects**, deploy the current project or select a version. Neither operation starts the controller.
- **[Web HIL](hil.md)** — In Edit or Presentation mode, choose **Run** or **Real-time simulation**. BotLab compiles and deploys the workspace, then starts the current version. The board runs the project's Python code and the browser simulates the physics. Stay connected while paused. Stop and wait for confirmation before switching or deleting versions.
- **[Robot Debug](real-ros-port.md)** — Both hardware calibration and **Run on robot** can move the motors. Over either connection, they require ROS, fresh feedback from the current session, any applicable lifecycle approval and confirmation of the motion.

**Project approval**

Only approve a trusted project. On first use of a project's [lifecycle steps](sim2real.md#板端控制权交接) or after the approval scope changes, review the device, build, commands and damping settings in BotLab. Select the checkbox and click **Save approval**. Saving leaves the project stopped. Start it manually only when the robot can safely perform the listed actions. The board keeps this approval. Closing SSH revokes only the current website authorization.

**Trust boundary**

Use only a trusted computer, board and website. Scripts on the paired origin can submit approvals. SSH authorizes a specific website, but local processes can forge the `Origin` header. Anyone with the direct token can deploy and run code. The board generates and retains its internal credentials. Hardware credentials never enter the BotLab project. Restrict access with a firewall and keep the board port off the public internet.

## 4. Troubleshooting

| Situation | What to do |
| --- | --- |
| Download or installation fails | Check that the computer can reach GitHub and the Python package index. For missing wheels, check the board's Python version, architecture and glibc. For SSH or SCP failures, check the target and login permissions. If venv or systemd user services are missing, restore them on the board before retrying. |
| Kernel build fails | Run `c++ --version` on the board. If `Python.h` is missing, install the development headers for the board's `python3`. For compiler errors about missing floating-point character conversions, upgrade the compiler and standard library. Repeat step 1. |
| Conflict at `~/.local/bin/omo` | The installer reports conflicts during preflight and leaves the existing file or symlink intact. Check what uses it and resolve the conflict before retrying step 1. |
| Port 50060 is busy on the computer | Check the existing tunnel. If the board and web origin match, click **Connect**. When switching boards or origins, close your old tunnel first and copy the second command from the new page. Leave unfamiliar processes running. |
| Port or service conflict on the board | On the board, use `ss -ltnp` to check port 50060 on loopback and private addresses and `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` to identify existing gateway and Agent services. Confirm their purpose and migration plan before making changes. Preserve existing configuration and credentials. |
| Direct connection fails | Verify the device ID, current token, network route, port and browser permission for local network access. After a network change, check `omo status` and update the WS address. If the browser blocks the connection, use SSH. |
| Legacy `--direct` | Stop the separate legacy service before upgrading. It only supports deployment and simulation. OMO leaves `~/botlab-direct` separate. Redeploy projects from a trusted workspace. |
| Robot debugging cannot load a message type | The OMO service did not load the workspace that defines the message. Run `omo status` on the board to see the recorded ROS environment. When it is missing or wrong, repeat step 1 with `--ros-setup <full path of that workspace's setup.bash>`. Stop a running service first as described in the next row. |
| Upgrade or “OMO is active” | Older installations need this one-time update to the connection helper. Stop the project in BotLab, wait for confirmation, disconnect and press Ctrl+C in the tunnel terminal if using SSH. On the computer, run `ssh user@board.local 'systemctl --user stop omo-hil.target'`, then repeat step 1 from an empty directory and connect with step 2. |
| Disconnect or reconnect | Stop the project, wait for confirmation and disconnect. For SSH, press Ctrl+C in the tunnel terminal to end forwarding and revoke the current website authorization. Disconnecting leaves the service running. If services stop or SSH drops, repeat only step 2 and check the last run's status before starting again. |
| Linger is disabled | The system may stop user services after the last login ends. Step 2 starts them on demand. For automatic startup at boot without login, enable autostart for `omo-hil.target` and ask the administrator to enable lingering for this account with `loginctl enable-linger`. |

## Further reading

- [Web HIL](hil.md) and the [direct-access protocol](board-channel.md)
- [Device profiles](sim2real.md), [robot debugging](real-ros-port.md), and [installation and releases](install-release.md) (dependencies, offline deployment, upgrades and rollback)
- [Control the page from a CLI](control-assistant.md), [Python SDK and CLI](sdk-cli.md), [error guide](error-guide.md)
- [Documentation index](README.md)
