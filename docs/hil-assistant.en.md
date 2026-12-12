# Install OMO on an offline Linux board and connect BotLab

[中文](hil-assistant.md)

Run both steps on **the computer running the BotLab web page**. The computer downloads the packages while the board stays offline. You can start without OMO or a source checkout on the computer. Replace `user@board.local` in every command with the board's SSH username and hostname or IPv4 address. Omit passwords and port numbers.

- The computer needs Python 3.10+, pip, ssh and scp.
- The board needs SSH access, x86_64 or aarch64 Linux, glibc 2.17+, standard CPython 3.10+, venv and systemd user services.

## 1. Install OMO on the board

Open a terminal in an **empty directory on your computer**. Choose the commands for your operating system. An AI assistant can perform this step using **only the SSH target supplied by the user**. If it is missing, ask for the username and address. Never guess or use the example address.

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

The installer checks the board over SSH. It downloads the `main` branch ZIP from the [official OMO repository](https://github.com/OpenLegged/onboard-magic-os) and matching dependencies on the computer, then transfers them to the board for offline installation. It starts three systemd user services for the OMO simulation, gateway and Agent. Wait for `OMO installed` before proceeding to step 2. Installation runs no project and keeps the pairing token private.

## 2. Open the tunnel and pair in your own terminal

**Run this command yourself in a private terminal on your computer.** It opens the SSH tunnel and displays the connection token. Keep the terminal open while using BotLab. On Windows, leave the quoted command unchanged because it runs on the board.

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local 'python3 ~/.omo/runtime/board_services.py info && exec sleep infinity'
```

In BotLab, open **Hardware → Add device**. Enter the gateway endpoint `ws://127.0.0.1:50060` and default device ID `omo-lab`. Paste the token directly from the terminal into the web page, save and confirm that the device connects.

The board runs the full controller and the browser simulates the physics. Apply a trusted project, then deploy it or select a version in **Deployed projects**. Once the simulation is ready, click **Run HIL** in the toolbar. Starting the project executes its Python code on the board. After **Stop** is confirmed, running again opens a new session. **Only HIL is currently available.** It works without a physical robot. The real robot option is disabled. Any configured device inspection records are read-only.

**For AI assistants**

Keep the token out of chat. Never run a command that displays it, read the token file or ask for the token. Report only verified status, the gateway endpoint and the device ID. Use `<token>` as a placeholder.

### Troubleshooting

| Situation | What to do |
| --- | --- |
| Download or installation fails | Check that the computer can reach GitHub and the Python package index. For missing wheels, check the board's Python version, architecture and glibc. For SSH or SCP failures, check the target and login permissions. If venv or systemd user services are missing, restore them on the board before retrying. |
| Port 50060 is busy on the computer | Check where the existing tunnel leads. If it already forwards to this board, the user can run `ssh -t user@board.local 'python3 ~/.omo/runtime/board_services.py info'` in a private terminal to view the token. Leave unfamiliar processes running. |
| Port or service conflict on the board | On the board, use `ss -ltnp` to check ports 50060 and 8766 and `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` to identify existing gateway and Agent services. Confirm their purpose and migration plan before making changes. Preserve existing configuration and credentials. |
| Upgrade or “OMO is active” | Stop the project in BotLab, wait for confirmation and disconnect. On the computer, run `ssh user@board.local 'systemctl --user stop omo-hil.target'`, then repeat both steps from an empty directory. |
| Disconnect or reconnect | To disconnect, stop the project, wait for confirmation and press Ctrl+C in the tunnel terminal. After an unexpected disconnect, repeat step 2 and check the last run's status before starting again. |
| Linger is disabled | User services usually start at login and may stop after the last session ends. For startup at boot without login, ask the board administrator to enable lingering for this account with `loginctl enable-linger`. |
