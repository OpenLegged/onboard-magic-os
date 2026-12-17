# Install OMO on an offline Linux board and connect BotLab

[中文](hil-assistant.md)

Run both steps on **the computer running the BotLab web page**. The computer downloads the packages while the board stays offline. You can start without OMO or a source checkout on the computer. Replace `user@board.local` in every command with the board's SSH username and hostname or IPv4 address. Omit passwords and port numbers.

- The computer needs Python 3.8+, pip, ssh and scp. The commands use curl on macOS and Linux, or PowerShell and `py -3` on Windows.
- The board needs SSH access, x86_64 or aarch64 Linux, glibc 2.17+, standard CPython 3.8+ with the GIL enabled, venv and systemd user services.
- Install the C++17 compiler (`c++`), a standard library with floating-point `std::to_chars` and `std::from_chars`, and matching CPython development headers (`Python.h`) **on the board** before starting. The computer needs no compiler for this workflow.
- The installer checks for glibc 2.17 or later. Individual wheels may require a newer version. The Python 3.8 offline download was verified with ARM64 platform tags for glibc 2.31.

Choose the OMO controller setup. The browser must support the HIL v2 handshake and the `omo` pipe. An installed board can also use a [direct LAN or USB link](hil.md#局域网和-usb-直连) for simulation on an isolated network.

## 1. Install OMO on the board

When BotLab links to this guide at a 40-character commit SHA, use that revision for both downloads. Substitute the SHA for `main` in the API and raw URLs below and append `--revision SHA` to the installer command, using the same SHA.

Open a terminal in an **empty directory on your computer** and copy the entire block for your operating system. The first install generates a device ID starting with `omo-` followed by 16 random hexadecimal characters. For a custom ID, add `--device ID` after `user@board.local` on the line that runs Python. Use 1–64 ASCII letters, digits, underscores or hyphens. The ID cannot start with `-`. Upgrades keep the original ID and reject a conflicting ID.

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

The installer checks the board over SSH, downloads the `main` ZIP from the [official OMO repository](https://github.com/OpenLegged/onboard-magic-os) and the dependencies on your computer, then transfers them to the board for offline installation. The board builds and verifies the required C++ compute kernel before the installer configures the device and systemd user units. The ROS 2 transport extension remains optional. A fresh install leaves the services stopped and login autostart disabled. Upgrades preserve existing autostart settings and ask you to stop active services before replacing them. Continue when you see `OMO installed`.

## 2. Start the required services and connect BotLab

Open **Hardware → Add device → Setup guide** and enter the board's SSH address under manual setup. **Copy the second command**, run it in a terminal on your computer and keep it open. The guide automatically fills in `--origin` for the current website. This example uses `https://botlab.enkeebot.com`.

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

The command sets up SSH forwarding. The board starts OMO if needed and waits for its gateway to be ready before authorizing the website. It never restarts a running service or launches a project.

Check that the `BotLab` origin in the terminal matches the current page. Return to **Add device** and enter only the `Device ID` and `Gateway` shown in the terminal. The default gateway is `ws://127.0.0.1:50060`. Save and click **Connect**. While this SSH session stays open, you can reconnect after refreshing the same website.

### After connecting

**HIL can move a physical robot.** The board runs the project's `lifecycle.on_start` and `on_stop` steps in the listed order. A damping step requires physical output checks, even in HIL. After normal completion or an explicit stop, the board sends damping commands to the robot only once simulation stop is confirmed.

**Review the stop steps when upgrading a project that controls hardware.** OMO follows `lifecycle.on_stop` and no longer calls `io.services.stop` automatically. If the driver needs an explicit disable command, include it in `on_stop`. A successful command alone cannot confirm that the robot has stopped moving.

- **Deploy only** — Under **Deployed projects**, deploy the current project or select a version. Neither operation starts the controller.
- **[Web HIL](hil.md)** — In Edit or Presentation mode, choose **Run** or **Real-time simulation**. BotLab compiles and deploys the workspace, then starts the current version. The board runs the project's Python code and the browser simulates the physics. Stay connected while paused. Stop and wait for confirmation before switching or deleting versions.
- **[Robot Debug](real-ros-port.md)** — Both hardware calibration and **Run on robot** can move the motors.

**Project approval**

Only approve a trusted project. On first use of a project's [lifecycle steps](sim2real.md#板端控制权交接) or after the approval scope changes, review the device, build, commands and damping settings in BotLab. Select the checkbox and click **Save approval**. Saving leaves the project stopped. Start it manually only when the robot can safely perform the listed actions. The board keeps this approval across SSH sessions.

**Trust boundary**

Use only a trusted computer, board and website. Scripts on the paired origin can submit approvals. The origin check blocks browser requests from other sites. Local processes can forge the `Origin` header. The board generates and retains its internal credentials. Hardware credentials never enter the BotLab project.

**For AI assistants**

Use only the SSH target supplied by the user. Ask for any missing username or address and whether the user wants a custom device ID in one message. Skip choices the user has already made. After installation, return the actual device ID from the installation result or step 2 output, the WebSocket URL and the complete second command. Use the actual web origin from the BotLab prompt. Accept only HTTPS or loopback HTTP origins, including just the scheme, host and nondefault port. If the origin is missing or invalid, direct the user to copy the second command from the web page. Never guess an ID or origin, or read credential files. Installation and pairing require no project execution or lifecycle approval.

### Troubleshooting

| Situation | What to do |
| --- | --- |
| Download or installation fails | Check that the computer can reach GitHub and the Python package index. For missing wheels, check the board's Python version, architecture and glibc. For SSH or SCP failures, check the target and login permissions. If venv or systemd user services are missing, restore them on the board before retrying. |
| Kernel build fails | Run `c++ --version` on the board. If `Python.h` is missing, install the development headers for the board's `python3`. For compiler errors about missing floating-point character conversions, upgrade the compiler and standard library. Repeat step 1. |
| Port 50060 is busy on the computer | Check the existing tunnel. If the board and web origin match, click **Connect**. When switching boards or origins, close your old tunnel first and copy the second command from the new page. Leave unfamiliar processes running. |
| Port or service conflict on the board | On the board, use `ss -ltnp` to check loopback port 50060 and `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` to identify existing gateway and Agent services. Confirm their purpose and migration plan before making changes. Preserve existing configuration and credentials. |
| Upgrade or “OMO is active” | Older installations need this one-time update to the connection helper. Stop the project in BotLab, wait for confirmation, disconnect and press Ctrl+C in the tunnel terminal. On the computer, run `ssh user@board.local 'systemctl --user stop omo-hil.target'`, then repeat step 1 from an empty directory and connect with step 2. |
| Disconnect or reconnect | Stop the project and wait for confirmation. Ctrl+C in the tunnel terminal ends forwarding and revokes the current browser connection without stopping the services. If services stop or SSH drops, repeat only step 2 and check the last run's status before starting again. |
| Linger is disabled | The system may stop user services after the last login ends. Step 2 starts them on demand. For automatic startup at boot without login, enable autostart for `omo-hil.target` and ask the administrator to enable lingering for this account with `loginctl enable-linger`. |
