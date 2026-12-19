# OMO usage guide (for AI assistants)

[中文](omo-assistant.md)

> This is the document that the AI prompt in BotLab's setup guide points to: the prompt is one sentence, and everything else is written here. The reader is an AI assistant the user has delegated the task to. Following this guide installs OMO on a board and starts it, then hands the user what they need to connect from BotLab; it then covers deploying projects, web HIL and robot debugging. Each topic in depth is linked under Further reading.

OMO deploys BotLab projects to a Linux board and runs their controller, control plan and models there. Once the board is installed you can deploy projects only, run web HIL, or debug the real robot through the project's `config/sim2real.yaml`.

## What an AI assistant must do

Use only the SSH target supplied by the user. Never guess an ID or origin, and never read the board's credentials such as `board.env`; use `omo token` for the direct token. Installation, start-up and pairing require no project execution or lifecycle approval.

- **Before installing**: ask in one message for any missing username or address and whether the user wants a custom device ID or a custom direct token. Skip choices the user has already made.
- **ROS environment**: when the board has ROS, add `--ros-setup <absolute path>` to the install command with the ROS environment script the robot's software actually uses (the vendor workspace's `setup.bash`); the installer never looks for it. You can find the path in the environment of the vendor's ROS node processes on the board (`CMAKE_PREFIX_PATH`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`); whether to confirm it with the user is your call. Without it the installed OMO serves web HIL only, and installing again with `--ros-setup` adds ROS. On an upgrade, omitting `--ros-setup` keeps the recorded path. Never change an `OMO_ROS_SETUP` the user session already provides. See ROS environment in step 1.
- **After installing**: start OMO with `omo start` on the board over SSH, choose the connection method by the rule below, and give the user what they need to connect from BotLab. The user makes the connection in the BotLab page and runs the SSH tunnel command in a terminal of their own.
- **Choosing the connection**: decide yourself; ask the user when you cannot tell.
  - Use **direct access** when the computer running BotLab can reach the board's private IPv4 address, usually because both are on the same LAN or USB network. The user only fills in a few fields in the page.
  - Use the **SSH tunnel** when the computer reaches the board over SSH only, for example across subnets, through a jump host or VPN, or when the board has no private IPv4 address. Fall back to it when the browser's local network permission blocks direct access. The user runs one command in a terminal and keeps that window open.
  - When both work and the user has no preference, use direct access.
- **SSH tunnel**: return the WebSocket URL and the complete SSH command. Use the actual web origin from the BotLab prompt. Accept only HTTPS or loopback HTTP origins, including just the scheme, host and nondefault port. If the origin is missing or invalid, direct the user to copy the second command from the web page.
- **Direct access**: return the device ID, a WebSocket URL the computer can reach and the direct token. The token is `botworld` by default, the one given with `--token` at installation, or whatever `omo token` shows on the board when you are not sure.

## Before you start

**Install once, then connect over SSH or directly over LAN or USB networking.** The computer running BotLab downloads the packages and transfers them over SSH. The board needs no internet access. You can start without OMO or a source checkout on the computer. Replace `user@board.local` in every command with the board's SSH username and hostname or IPv4 address. Omit passwords and port numbers.

- The computer needs Python 3.8+, pip, ssh and scp. The commands use curl on macOS and Linux, or PowerShell and `py -3` on Windows.
- The board needs SSH access, x86_64 or aarch64 Linux, glibc 2.17+, standard CPython 3.8+ with the GIL enabled, venv and systemd user services.
- Install a C++17 compiler (`c++`), its standard library and matching CPython development headers (`Python.h`) **on the board** before starting. With libstdc++ 9 or 10, the [compute kernel](install-release.md#执行内核) uses CPython for floating-point conversions. The computer needs no compiler for this workflow.
- The installer checks for glibc 2.17 or later. Individual wheels may require a newer version. The Python 3.8 offline download was verified with ARM64 platform tags for glibc 2.31.
- Installation and start-up both run over SSH. When SSH needs a password or asks to confirm the host key, the command prompts in the terminal. Then have the user run the commands in this guide in a terminal of their own.

Use matching versions of OMO and BotLab. The updated setup guide offers both connection methods in step 2. Skip ahead to step 2 if the matching version is already installed.

## 1. Install OMO on the board

When BotLab links to this guide at a revision (a tag or a 40-character commit SHA), use that revision for both downloads. Substitute it for `main` in the API and raw URLs below and append `--revision <revision>` to the installer command, using the same revision.

Open a terminal in an **empty directory on your computer** and copy the entire block for your operating system. The first install generates a device ID starting with `omo-` followed by 16 random hexadecimal characters. For a custom ID, add `--device ID` after `user@board.local` on the line that runs Python. Use 1–64 ASCII letters, digits, underscores or hyphens. The ID cannot start with `-`. Upgrades keep the original ID and reject a conflicting ID. When the board has ROS, also add `--ros-setup /absolute/path/setup.bash` on that line: the ROS environment script the robot's software actually uses, see ROS environment below. For a direct token of the user's own, add `--token TOKEN`, see Direct token below.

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

**Direct token** The direct token is the credential BotLab uses to connect to the board over LAN or USB. Without `--token`, a first installation uses `botworld` and an upgrade keeps the token already on the board. When other people share the board's network, set one of the user's own at installation with `--token`: 1–128 letters, digits or `.`, `_`, `+` and `-`, starting with a letter or digit. A later upgrade with a different `--token` replaces it, and OMO must be stopped first. `botworld` is a public default: anyone who knows it can connect to the board on the same network, deploy and run code. Run `omo token` on the board to see the current token. It starts no service and changes nothing.

The installer links `~/.local/bin/omo` to `~/.omo/runtime/current/bin/omo` on the board and leaves your shell configuration unchanged. Use `omo` in a new login session. If your shell cannot find it, use the full path, for example `~/.local/bin/omo status`, or run `export PATH="$HOME/.local/bin:$PATH"` in the current terminal.

## 2. Start OMO and hand over the connection details

After installation OMO is stopped. Run this command over SSH from the computer. It starts OMO and reads the device ID, the candidate addresses and the direct token in one go:

```bash
ssh user@board.local '~/.local/bin/omo start && ~/.local/bin/omo token'
```

Replace `user@board.local` with the board's SSH target. `omo start` starts the service if needed. It starts no project and changes no autostart setting; when OMO is already running, it reuses the service. The SSH tunnel needs no token, so `~/.local/bin/omo start` alone is enough there. To check the state without starting anything, use `status` instead of `start`.

| Output | Meaning |
| --- | --- |
| `Device ID` | The device ID |
| `SSH gateway` | The WebSocket URL for the SSH tunnel, always `ws://127.0.0.1:50060` |
| `Direct gateway candidates` | The WebSocket URLs for direct access, one per private IPv4 address of the board |
| `Direct token` | The direct token |

Both methods use the same service, and the user can switch to the other at any time. Choose one by the rule under What an AI assistant must do.

### Direct access (LAN / USB)

1. Pick a `Direct gateway candidates` address that the computer running BotLab can reach, such as `ws://192.168.1.20:50060`. When the SSH target is itself one of the candidates, pick that one. The candidates are only the addresses on the board's interfaces, and some may be unreachable from the computer. When you can run commands on the computer, confirm that port 50060 on the address is reachable, for example with `nc -z -w 2 192.168.1.20 50060`. Otherwise give the user every candidate. With no candidate, use the SSH tunnel. USB must provide a network interface.
2. Give the user these three values:

   ```text
   Device ID:    <Device ID>
   WS address:   ws://<private IPv4 address of the board>:50060
   Direct token: <Direct token>
   ```

3. Ask the user to open **Hardware → Add device** in BotLab, enter the device ID and the WS address, save and click **Connect**, and to allow local network access when the browser prompts. The token field can stay empty: its default is `botworld`. For a board with a token of the user's own, or with the random token an earlier installer generated, the user enters what `Direct token` shows.

The token never travels on the network: the page and the board derive keys from it and encrypt and authenticate messages over `ws://`. Never enter it under **Use legacy direct access**: that route sends the token in plain text.

### SSH tunnel

1. Give the user this complete command and ask them to run it in a terminal on their computer and keep the window open:

   ```bash
   ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
   ```

   Replace `user@board.local` with the board's SSH target and `--origin` with the web origin from the BotLab prompt; the example shows `https://botlab.enkeebot.com`. If the origin is missing or invalid, direct the user to copy the second command from the web page. The user runs this command: the tunnel has to stay open in that terminal, so never put it in the background.
2. Also give the user the device ID and the WebSocket URL `ws://127.0.0.1:50060`. Once the command runs, the terminal shows three lines: `Device ID`, `Gateway` and `BotLab`. Ask the user to check that `BotLab` matches the current page, then enter the `Device ID` and `Gateway` under **Hardware → Add device**, save and click **Connect**.

The tunnel forwards a local port to the board and authorizes that one web origin. No direct token is needed. While the terminal stays open, the user can reconnect after refreshing the same website.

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

Use only a trusted computer, board and website. Scripts on the paired origin can submit approvals. SSH authorizes a specific website, but local processes can forge the `Origin` header. Anyone with the direct token can deploy and run code, and the default token `botworld` is public. The board generates and retains its internal credentials. Hardware credentials never enter the BotLab project. Restrict access with a firewall and keep the board port off the public internet.

## 4. Troubleshooting

| Situation | What to do |
| --- | --- |
| Download or installation fails | Check that the computer can reach GitHub and the Python package index. For missing wheels, check the board's Python version, architecture and glibc. For SSH or SCP failures, check the target and login permissions. If venv or systemd user services are missing, restore them on the board before retrying. |
| Kernel build fails | Run `c++ --version` on the board. If `Python.h` is missing, install the development headers for the board's `python3`. For compiler errors about missing floating-point character conversions, upgrade the compiler and standard library. Repeat step 1. |
| Conflict at `~/.local/bin/omo` | The installer reports conflicts during preflight and leaves the existing file or symlink intact. Check what uses it and resolve the conflict before retrying step 1. |
| Port 50060 is busy on the computer | Check the existing tunnel. If the board and web origin match, click **Connect**. When switching boards or origins, close your old tunnel first and copy the second command from the new page. Leave unfamiliar processes running. |
| Port or service conflict on the board | On the board, use `ss -ltnp` to check port 50060 on loopback and private addresses and `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` to identify existing gateway and Agent services. Confirm their purpose and migration plan before making changes. Preserve existing configuration and credentials. |
| Direct connection fails | Run the step 2 command again and check the device ID, the WS address and `Direct token`. A random token from an earlier installer has to be entered by hand; left empty, the page tries `botworld`. Confirm that the computer can reach port 50060 on the address, that the browser may access the local network, and that the BotLab page was opened over HTTPS or a loopback address. After a network change, check `omo status` and update the WS address. When it still fails, use the SSH tunnel. |
| Changing the direct token | Stop OMO as described under Upgrade or “OMO is active” below, repeat step 1 with `--token NEWTOKEN`, then start and connect as in step 2. |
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
