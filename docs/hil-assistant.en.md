# Install OMO on an offline Linux board and connect BotLab

[中文](hil-assistant.md)

Run both steps on **the computer running the BotLab web page**. The computer downloads the packages while the board stays offline. You can start without OMO or a source checkout on the computer. Replace `user@board.local` in every command with the board's SSH username and hostname or IPv4 address. Omit passwords and port numbers.

- The computer needs Python 3.10+, pip, ssh and scp.
- The board needs SSH access, x86_64 or aarch64 Linux, glibc 2.17+, standard CPython 3.10+, venv and systemd user services.

## 1. Install OMO on the board

Open a terminal in an **empty directory on your computer** and use the commands for your operating system. The first install generates a device ID starting with `omo-` followed by 16 random hexadecimal characters. For a custom ID, append `--device ID` to the install command. Use 1–64 ASCII letters, digits, underscores or hyphens. The ID cannot start with `-`. Upgrades keep the original ID and reject a conflicting ID.

**macOS or Linux**

```bash
curl -fsSL https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py -o install_board.py && python3 install_board.py user@board.local
```

**Windows PowerShell**

Run one line at a time. Continue only if the first line succeeds.

```powershell
Invoke-WebRequest -UseBasicParsing -Uri 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py' -OutFile install_board.py -ErrorAction Stop
py -3 install_board.py user@board.local
```

The installer checks the board over SSH, downloads the `main` ZIP from the [official OMO repository](https://github.com/OpenLegged/onboard-magic-os) and the dependencies on your computer, then transfers them to the board for offline installation. It configures the device and systemd user units. A fresh install leaves the services stopped and login autostart disabled. Upgrades preserve existing autostart settings and never stop running services. Continue when you see `OMO installed`.

## 2. Start the required services and connect BotLab

Open **Hardware → Add device → Setup guide** and enter the board's SSH address under manual setup. **Copy the second command**, run it in a terminal on your computer and keep it open. The guide automatically fills in `--origin` for the current website. This example uses `https://botlab.enkeebot.com`.

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

The command sets up SSH forwarding. The board starts OMO if needed and waits for its gateway to be ready before authorizing the website. It never restarts a running service or launches a project.

Return to **Add device** and enter the `Device ID` and `Gateway` shown in the terminal. The default gateway is `ws://127.0.0.1:50060`. Save and click **Connect**. While this SSH session stays open, you can reconnect after refreshing the same website.

**HIL can move a physical robot.** The board runs the project's `lifecycle.on_start` and `on_stop` steps in the listed order. A damping step requires physical output checks, even in HIL. After normal completion or an explicit stop, the board sends damping commands to the robot only once simulation stop is confirmed.

Open a trusted project and click **Run**. BotLab compiles and deploys the workspace, then starts the current version. The board executes the project's Python code and the browser simulates the physics. After the first physics step, click **Pause** to hold the simulation. Keep the page connected. **Resume** continues the same run if the workspace is unchanged. Choose **Stop** in the run menu to end the session. Under **Deployed projects**, select a version or click **Deploy current project** to compile and deploy edits without starting a run. Wait for **Stop** to finish before switching or deleting versions. Keep Edit or Presentation mode for HIL. In [Robot Debug](real-ros-port.md), running a project can move the physical robot.

**Project approval**

On first use or after the plan changes, review the device, build, commands and damping settings in BotLab. Only approve a trusted project. Select the checkbox and click **Save approval**. The board keeps this approval across SSH sessions. Saving leaves the project stopped. Click **Run** again only when the robot can safely perform the listed actions.

**Trust boundary**

Use only a trusted computer, board and website. Scripts on the paired origin can submit approvals. The origin check blocks browser requests from other sites. Local processes can forge the `Origin` header. The board generates and retains its internal credentials. Hardware credentials never enter the BotLab project.

**For AI assistants**

Use only the SSH target supplied by the user. Ask for any missing username or address and whether the user wants a custom device ID in one message. Skip choices the user has already made. Return the complete second command using the actual web origin from the BotLab prompt. Accept only HTTPS or loopback HTTP origins, including just the scheme, host and nondefault port. If the origin is missing or invalid, direct the user to copy the second command from the web page. Never guess the origin or read credential files.

### Troubleshooting

| Situation | What to do |
| --- | --- |
| Download or installation fails | Check that the computer can reach GitHub and the Python package index. For missing wheels, check the board's Python version, architecture and glibc. For SSH or SCP failures, check the target and login permissions. If venv or systemd user services are missing, restore them on the board before retrying. |
| Port 50060 is busy on the computer | Check the existing tunnel. If the board and web origin match, click **Connect**. When switching boards or origins, close your old tunnel first and copy the second command from the new page. Leave unfamiliar processes running. |
| Port or service conflict on the board | On the board, use `ss -ltnp` to check loopback port 50060 and `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` to identify existing gateway and Agent services. Confirm their purpose and migration plan before making changes. Preserve existing configuration and credentials. |
| Upgrade or “OMO is active” | Older installations need this one-time update to the connection helper. Stop the project in BotLab, wait for confirmation, disconnect and press Ctrl+C in the tunnel terminal. On the computer, run `ssh user@board.local 'systemctl --user stop omo-hil.target'`, then repeat step 1 from an empty directory and connect with step 2. |
| Disconnect or reconnect | Stop the project and wait for confirmation. Ctrl+C in the tunnel terminal ends forwarding and revokes the current browser connection without stopping the services. If services stop or SSH drops, repeat only step 2 and check the last run's status before starting again. |
| Linger is disabled | The system may stop user services after the last login ends. Step 2 starts them on demand. For automatic startup at boot without login, enable autostart for `omo-hil.target` and ask the administrator to enable lingering for this account with `loginctl enable-linger`. |
