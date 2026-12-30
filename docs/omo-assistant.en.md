# OMO usage guide (for AI assistants)

[中文](omo-assistant.md)

> The AI prompt in BotLab’s setup guide links here. Install OMO, start it and give the user the details they need to connect from BotLab. Once connected, they can deploy projects, run web HIL and debug the robot. See Further reading for details.

OMO deploys BotLab projects to a Linux board and runs their controller, control plan and models there. Once the board is installed you can deploy projects only, run web HIL, or debug the real robot through the project's `config/sim2real.yaml`.

## What an AI assistant must do

Use only the SSH target supplied by the user. Never guess an installed device’s ID or the web origin or read credential files such as `board.env` and `direct.token`. Have the user check a custom or older token with `omo token` in their own terminal and enter it directly in BotLab. Only run `omo token` on the board yourself if the user explicitly asks you to retrieve or provide their token. Share it privately with that user only. Keep tokens out of projects and logs. Installation, start-up and pairing require no project execution or lifecycle approval.

- **Before installing** combine the SSH username and board IP or hostname from the prompt as `user@host`. Treat blanks and `[fill in]` as missing. Ask in one message for the missing SSH details and whether the user wants a custom direct token. Skip choices the user has already made. The optional robot name helps identify the model or suggest a new device ID. Never use it as an SSH target or overwrite an existing ID.
- **Device ID** defaults to `omo` on a new board. BotLab selects the first unused ID in the current hardware list, starting with `omo`, then `omo-1`, `omo-2` and so on. Prefer the suggested ID if the prompt includes one. You may also choose a recognizable name based on the actual robot model, board name or role, such as `go2-lab` or `rdk-x5`. Honor any ID the user specifies. You do not need to ask just for a name. Keep the existing ID when upgrading or reinstalling; pass `--device NEWID` only when the user explicitly asks to change it, and stop the service first if it is running.
- **ROS environment**: when the board has ROS, add `--ros-setup <absolute path>` to the install command with the ROS environment script the robot's software actually uses (the vendor workspace's `setup.bash`); the installer never looks for it. You can find the path in the environment of the vendor's ROS node processes on the board (`CMAKE_PREFIX_PATH`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`); whether to confirm it with the user is your call. Without it the installed OMO serves web HIL only, and installing again with `--ros-setup` adds ROS. On an upgrade, omitting `--ros-setup` keeps the recorded path. Never change an `OMO_ROS_SETUP` the user session already provides. See ROS environment in step 1.
- **Default to direct access and boot autostart after installation.** Run `omo start --autostart` over SSH. Verify the result in step 2, then give the user the device ID and a reachable LAN or USB network WS address. The user connects in BotLab. For new devices, **Connection token** is prefilled with `botworld`. Users with custom or older tokens need to replace it. Skip the choice of connection method and the tunnel command.
- **Use the SSH tunnel only if the direct address or port is unreachable or the user explicitly requests it.** Confirm that SSH allows port forwarding and follow the fallback instructions in step 2. The user runs the command in their own terminal and keeps it open. If the browser denies access, check the site settings for BotLab first and retry.

## Before you start

**Install once over SSH, then connect directly over LAN or USB networking by default.** The computer running BotLab downloads the packages and transfers them over SSH. The board needs no internet access. You can start without OMO or a source checkout on the computer. Replace `user@board.local` in every command with the board's SSH username and hostname or IPv4 address. Omit passwords and port numbers.

- The computer needs Python 3.8+, pip, ssh and scp. The commands use curl on macOS and Linux, or PowerShell and `py -3` on Windows.
- The board needs SSH access, x86_64 or aarch64 Linux, glibc 2.17+, standard CPython 3.8+ with the GIL enabled, venv and systemd user services.
- The board needs no C++ compiler: OMO is pure Python. A compiler (`c++`) and matching CPython development headers (`Python.h`) are needed only for the optional ROS 1 and ROS 2 transport extensions; the installer skips an extension when they are missing.
- The installer checks for glibc 2.17 or later. Individual wheels may require a newer version. The Python 3.8 offline download was verified with ARM64 platform tags for glibc 2.31.
- Installation and start-up both run over SSH. When SSH needs a password or asks to confirm the host key, the command prompts in the terminal. Then have the user run the commands in this guide in a terminal of their own.

Use matching versions of OMO and BotLab. Skip ahead to step 2 if the matching version is already installed.

## 1. Install OMO on the board

When BotLab links to this guide at a revision (a tag or a 40-character commit SHA), use that revision for both downloads. Substitute it for `main` in the API and raw URLs below and append `--revision <revision>` to the installer command, using the same revision.

Open a terminal in an **empty directory on your computer** and copy the entire block for your operating system. Adjust the line that runs Python before running it.

- For a new board, the examples use `--device omo` to set the default device ID. Replace `omo` if you chose a different ID. Use 1–64 ASCII letters, digits, underscores or hyphens. The ID cannot start with `-`. Omitting `--device` on a first install triggers the installer’s random naming.
- For an upgrade or reinstall, remove `--device omo` to keep the ID recorded on the board. Check it with `omo status` if needed. To change the ID, pass `--device NEWID`: the internal credentials, the direct token and `~/botlab` stay as they are, and the entry saved under **Add device** in BotLab must be added again with the new ID. The installer refuses to change the ID while the service is running; stop it first as described in Troubleshooting and repeat.
- When the board has ROS, add `--ros-setup /absolute/path/setup.bash` for the environment script the robot actually uses. See ROS environment below. For a custom direct token, add `--token TOKEN` as described under Direct token.

The command tries the GitHub Contents API first. If that download fails or times out, it tries the raw URL. A successful download runs the installer once.

**macOS or Linux**

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local --device omo
```

**Windows PowerShell**

```powershell
& {
  $params = @{ UseBasicParsing=$true; TimeoutSec=30; OutFile='install_board.py'; ErrorAction='Stop' }
  try { Invoke-WebRequest @params -Headers @{ Accept='application/vnd.github.raw+json' } -Uri 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' }
  catch { Invoke-WebRequest @params -Uri 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py' }
  py -3 install_board.py user@board.local --device omo
}
```

The installer checks the board over SSH, downloads the selected revision (default `main`) of the [official OMO repository](https://github.com/OpenLegged/onboard-magic-os) and the runtime dependencies (including `cryptography`) on your computer, then transfers them to the board for offline installation. The board builds no compute kernel; when a ROS environment is present it builds and verifies the optional ROS 1 and ROS 2 transport extensions before the installer configures the device and systemd user units. A fresh install leaves the services stopped and login autostart disabled. Upgrades preserve existing autostart settings. When the service is running, the installer stops it itself (a running session ends with it) before it replaces the units; a reinstall of the same version that changes no unit leaves it running. If the stop fails or times out, the installation stops and the previous release stays usable. Continue when you see `OMO installed`.

**ROS environment** When the board has ROS, the installation names the ROS environment script the robot's own software uses: the vendor workspace's `setup.bash`. The installer never looks for it, so add `--ros-setup /absolute/path/setup.bash` to the install command. Robot debugging loads the vendor messages through this script. Confirm the path with the robot's vendor or on site, or read the environment of the vendor's ROS node processes on the board (`CMAKE_PREFIX_PATH`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`): the `setup.bash` in a workspace's result space is the one. Without `/opt/ros` and without these variables on the vendor's processes, the board has no ROS and the option is not needed. `/opt/ros/<distro>/setup.bash` alone is not enough; it carries no vendor messages. Web HIL needs no ROS.

The installer first tries that script: when ROS does not load from it, the installation stops and the board is left as it was. Otherwise the path is recorded in `~/.omo/runtime/ros.env` and upgrades keep it, so it need not be passed again. Without the option and without a record, the installed OMO serves web HIL only; robot debugging then reports that it cannot load a message type, and installing again with `--ros-setup` fixes that. When the user session already sets `OMO_ROS_SETUP` for services (for example through `~/.config/environment.d`), the installer leaves it alone. Run `omo status` on the board to see the recorded environment.

**Direct token** A fresh install without `--token` uses the public default `botworld`. Anyone who can reach the board and knows its token can connect, deploy and run code. On shared networks, have the user set a custom token in their own terminal with the installer's `--token` option. The token must contain 1–128 ASCII characters, starting with a letter or digit. The remaining characters can be letters, digits or `.`, `_`, `+` and `-`.

Upgrades keep the existing token by default. To change it, stop OMO first and pass the new value with `--token`. The user can run `omo token` on the board to see the current token. This command leaves the service state and token unchanged.

The installer links `~/.local/bin/omo` to `~/.omo/runtime/current/bin/omo` on the board and leaves your shell configuration unchanged. Use `omo` in a new login session. If your shell cannot find it, use the full path, for example `~/.local/bin/omo status`, or run `export PATH="$HOME/.local/bin:$PATH"` in the current terminal.

## 2. Start OMO and hand over the connection details

Run this command on the computer using the board account that installed OMO. It keeps OMO running after the last SSH session ends and starts it at boot without a login. Only the OMO service starts at boot. Projects stay stopped.

```bash
ssh user@board.local '~/.local/bin/omo start --autostart'
```

When lingering needs to be enabled, `--autostart` first tries `loginctl --no-ask-password enable-linger`. If permission is denied, it tries `sudo -n` for this step only. It never prompts for or reads a sudo password. If both attempts are denied, follow Troubleshooting below to get help from the user or administrator.

**Verify the result.** Report that OMO will stay online after logout and start at boot only if the command succeeds and shows `OMO: running`, `Linger: yes`, `omo-hil.target: enabled` and `Boot autostart: yes`. On a nonzero exit code, follow Troubleshooting below even if the output says `running`. Use `omo status` for a read-only check.

Tell the user that lingering keeps the account's systemd user manager running without a login and affects other services under the same account. The default token `botworld` is public. Set a custom token in step 1 on shared networks. If the user wants to start OMO while preserving the current settings, use `omo start`. Without lingering, the service may stop after the last login session ends.

### Connect directly over LAN or USB networking by default

1. Read the `Device ID`. From `Direct gateway candidates`, choose a WS address the computer running BotLab can reach, such as `ws://192.168.1.20:50060`. Prefer the IP address used for SSH if listed. USB must provide a network interface. If you can run commands on the computer, test the port using the actual candidate address, for example with `nc -z -w 2 192.168.1.20 50060`. Otherwise list the candidates for the user to try. Skip the `SSH gateway` loopback address for direct access.
2. Give the user the actual device ID from the start command and the selected WS address. Under **Hardware → Add device**, have them check the prefilled ID and enter the WS address. If the ID differs, replace it with the actual board ID.
3. For new devices, **Connection token** is prefilled with `botworld`. Keep that value for a first install without `--token`. Upgrades without `--token` preserve the board's existing token. If the user set a custom token or an older installer generated a random token, have the user replace the prefilled value with that token. If unsure, they can run `omo token` in a terminal on the board and enter the `Direct token` value directly in BotLab.
4. Save the new device. BotLab starts a direct connection automatically when idle. If it does not, click **Connect**. Allow local network access when the browser prompts. The page and board derive keys from the token to encrypt and authenticate messages over `ws://`. The direct handshake never sends the token.

### Fallback (SSH tunnel)

Current BotLab connects directly over WebSocket. Use these steps only with clients that still support SSH tunnels. Check that the board lists `--autostart` in `board_services.py connect --help`.

1. In the connection failure dialog, ask the user to select **Use SSH tunnel** and enter the board’s SSH address (such as `user@board.local`) to generate the command. They can also expand **Manual setup** in the setup guide, enter the address and expand **SSH tunnel options**.
2. Give the user the complete tunnel command. Ask them to run it in a terminal on the computer and keep the window open.

   ```bash
   ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --autostart --origin https://botlab.enkeebot.com'
   ```

   Replace `user@board.local` with the board's SSH target and the value of `--origin` with the actual web origin from the BotLab prompt. Accept only HTTPS or loopback HTTP origins, including just the scheme, host and nondefault port. If the origin is missing or invalid, ask the user to copy the command from **SSH tunnel options** under **Manual setup** on the current page. Never assume the example origin. Keep the tunnel in the foreground. The command runs `board_services.py connect --autostart` on the board: it starts the service and enables lingering and boot autostart the way `omo start --autostart` does, and authorizes the current web origin only once both are verified. The output shows `Boot autostart: yes` and `BotLab: <origin>`. When autostart cannot be configured, the command exits non-zero with the same error as `omo start --autostart` and authorizes nothing; follow the troubleshooting notes and retry. To connect for troubleshooting only, drop `--autostart`: the boot settings stay unchanged and the service may stop after logout.
3. Give the user the device ID and the WS address `ws://127.0.0.1:50060`. Ask them to verify `Device ID` and `Gateway` in the terminal and confirm that `BotLab` matches the current web origin.
4. In the connection failure dialog, click **Save SSH address and connect**. BotLab updates that device’s WS address to `ws://127.0.0.1:50060` and starts connecting. The user can also enter that address manually when adding or editing a device, save and click **Connect** if needed.
5. If the browser prompts, allow BotLab to access the computer’s loopback address (`127.0.0.1`).

The tunnel forwards a local port to the board. The terminal command authorizes the current web origin on the board. Browser permission is separate. While the terminal stays open, the user can reconnect after refreshing the same website.

## 3. After connecting

Both connections share one device ID, the projects and run history in `~/botlab`, project approvals and an exclusive device lock. A phone and a computer can connect directly at the same time if at least one supports dual connections. Connect the computer first when using an SSH tunnel. Either can start a run when idle. Only the starter can control or stop it. The other can keep observing. If the starter disconnects, wait for shutdown and restoration to finish before explicitly starting a new run.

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
| Conflict at `~/.local/bin/omo` | The installer reports conflicts during preflight and leaves the existing file or symlink intact. Check what uses it and resolve the conflict before retrying step 1. |
| Port 50060 is busy on the computer when starting the SSH tunnel | Check the existing tunnel. If the board and web origin match, click **Connect**. When switching boards or origins, close your old tunnel first and update the origin in the command. Leave unfamiliar processes running. |
| Port or service conflict on the board | On the board, use `ss -ltnp` to check port 50060 on loopback and private addresses and `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` to identify existing gateway and Agent services. Confirm their purpose and migration plan before making changes. Preserve existing configuration and credentials. |
| Browser denies access | First check the site settings for BotLab in the browser, allow the relevant access and retry. Both connection methods may prompt for permission. Browsers may manage local network and loopback access separately. Switching to a tunnel does not automatically grant access. |
| Direct connection fails | Repeat the start command from step 2 and check the device ID and WS address. Ask the user to check the connection token with `omo token` in their own terminal and replace the prefilled `botworld` if they have a custom or older token. Confirm that the BotLab page was opened over HTTPS or a loopback address. After a network change, check `omo status` and update the WS address. If the computer cannot reach port `50060` on the board’s private address but SSH allows port forwarding, the user can select **Use SSH tunnel**. |
| Changing the direct token | Stop OMO as described under Upgrade or “OMO is active” below, repeat step 1 with `--token NEWTOKEN`, then start and connect as in step 2. |
| Robot debugging cannot load a message type | The OMO service did not load the workspace that defines the message. Run `omo status` on the board to see the recorded ROS environment. When it is missing or wrong, repeat step 1 with `--ros-setup <full path of that workspace's setup.bash>`; the installer stops a running service. Start and connect again as in step 2 afterwards. |
| Upgrade OMO | Stop the project first. In BotLab, open the device details and expand **Upgrade OMO**. Make the package on a computer with internet access, then choose the file to upload and install it over the existing WebSocket connection, without SSH. Reconnect to see the result. If the new version cannot be installed or started, the board restores the previous one. If the details show no such section, upgrade once over SSH as described in the next row. On a Rockchip board the pack command includes `--accelerator rknn`, so the package also installs or updates the NPU tools (about 409 MB); an older OMO answers such a package with `unsupported upgrade package format 2` — upgrade once over SSH as in the next row. |
| Upgrade over SSH, or “OMO is active” | Stop the project in BotLab, wait for confirmation and disconnect; press Ctrl+C in the tunnel terminal if using SSH. Then repeat step 1 from an empty directory: the installer stops a running service itself, and you start and connect again with step 2. To change the device ID the installer does not stop the service: first run `ssh user@board.local 'systemctl --user stop omo-hil.target'` on the computer, then repeat step 1 with `--device NEWID`. An older installer that reports `OMO is active` needs the same manual stop first. |
| Disconnect or reconnect | Stop the project, wait for confirmation and disconnect. For SSH, press Ctrl+C in the tunnel terminal to end forwarding and revoke the current website authorization. Disconnecting leaves the service running. If services stop or SSH drops, repeat only step 2 and check the last run's status before starting again. |
| Permission denied when enabling lingering | Have the user run `sudo loginctl enable-linger "$(id -u)"` in a board terminal as the account that installed OMO, then run `~/.local/bin/omo start --autostart` (or the tunnel command again when it carries `--autostart`) and verify the result in step 2. Use sudo only for the first command. If sudo is unavailable, ask the administrator to enable lingering for that account. |
| Older version rejects `--autostart` | If the board has `omo-hil.target` and `omo start`, no upgrade is needed. As the account that installed OMO, run `loginctl enable-linger "$(id -u)"` on the board (ask the administrator if permission is denied), then `systemctl --user enable omo-hil.target && ~/.local/bin/omo start`. Verify that the service is running, `loginctl show-user "$(id -u)" -p Linger` returns `Linger=yes` and `systemctl --user is-enabled omo-hil.target` returns `enabled`. |

## Further reading

- [Web HIL](hil.md) and the [direct-access protocol](board-channel.md)
- [Device profiles](sim2real.md), [robot debugging](real-ros-port.md), and [installation and releases](install-release.md) (dependencies, offline deployment, upgrades and rollback)
- [Control the page from a CLI](control-assistant.md), [Python SDK and CLI](sdk-cli.md), [error guide](error-guide.md)
- [Documentation index](README.md)
