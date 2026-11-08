# OpenOCD RTT Capture

This reference covers text logs on channel 0 by default. For VOFA+ binary telemetry on channel 1, read [VOFA+ connection and capture](vofa.md). Do not start this script while `Framework/tools/openocd/vofa.cfg` already owns the probe; use that service's existing ports instead.

Run the bundled script from the project root. The paths below are relative to the project root. It starts its own OpenOCD, searches RAM for the RTT control block, and mirrors the selected channel's raw bytes to stdout and a file. OpenOCD logs stay separate. It does not build, flash, or issue reset commands; the supplied OpenOCD config must also avoid reset/flash actions for capture-only requests.

For an ordinary capture, use the default **10 seconds**. Use `--duration SECONDS` for another positive duration; use `--continuous` only when the user requests ongoing capture. Those options are mutually exclusive. An idle channel can produce an empty file; a TCP connection alone does not prove RTT data was observed.

Windows PowerShell or CMD:

```bat
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .agents\skills\rmcb\scripts\capture_rtt.ps1 --duration 10
```

The PowerShell script owns the child process and uses a `finally` block to close resources and terminate that child. Windows PowerShell is built in; Python is not required.

Git Bash:

```bash
bash .agents/skills/rmcb/scripts/capture_rtt.sh --duration 10
```

Use Git Bash rather than WSL with Windows `openocd.exe`. The Bash version uses `timeout` for bounded captures. Both scripts respect the `OPENOCD` environment variable; `--openocd PATH` takes precedence. Use `--help` for all options.

## Target and output

- Power the board, connect ST-Link over SWD, and ensure the desired firmware is already running and writing RTT data.
- Defaults are the RMCB STM32F407: `openocd.cfg`, SRAM search `0x20000000` / `0x20000`, channel 0, polling 10 ms, startup timeout 15 seconds, output `log/rtt.txt`.
- Output parent directories are created automatically after TCP connection succeeds. The project ignores `log/` in Git.
- `--output PATH` replaces that file after TCP connection succeeds. Use `--append` to retain existing bytes. Do not overwrite a user-specified existing capture unless replacement is intended; choose another output path when needed.
- A free local port is selected automatically; `--port N` overrides it. Selection and binding are separate, so a collision can still cause startup failure.
- Avoid another debugger using the same probe. Scripts only terminate their own child; other OpenOCD processes are not rejected or killed by name.
- Stop continuous capture with Ctrl+C. Graceful interruption runs cleanup; forced process termination or closing the host can bypass it. If cleanup is bypassed, identify the owned process before stopping it; never kill all OpenOCD processes.
- Unexpected TCP closure or OpenOCD exit is a failure, including during continuous capture. Keep any partial capture and report the error. Do not automatically flash, reset, or repeatedly retry to repair a capture failure.

Example overrides:

```bat
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .agents\skills\rmcb\scripts\capture_rtt.ps1 --config openocd.cfg --output log/session.txt --channel 0 --rtt-address 0x20000000 --rtt-size 0x20000 --duration 10
```

## Failure checks

- Probe open failure: check power, USB/driver, and whether a debugger owns the probe. Do not stop an unrelated session automatically.
- No RTT control block: check the flashed image, retained RTT symbols, and RAM search range. CCM on this target uses `--rtt-address 0x10000000 --rtt-size 0x10000`.
- To inspect an ELF in PowerShell, use `arm-none-eabi-nm build\Debug\RMCB.elf | Select-String _SEGGER_RTT`. First confirm the ELF exists, `nm` succeeded, and the image matches the flashed firmware. A successful symbol query with no match suggests RTT was not linked, was removed, or symbols were stripped; it does not alone establish the board's state.
- Connected but idle: check channel selection and whether the firmware is running and producing new output. Logs emitted before attachment may already have been consumed or overwritten.

Report the capture path, duration, whether bytes were observed, and any failure. A build alone cannot establish board functionality; observed RTT output only validates the behavior visible in that capture.
