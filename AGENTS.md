# Repository Guidelines

## Project Structure

This repository contains the STM32F103C8T6 line-following firmware for the Wildfire expansion board. `USER/main.c` initializes the board and runs the control loop. `USER/line_follow.c` handles sensor voting, steering, and line recovery. `HAREWER/` contains the motor, PWM, encoder, GPIO, OLED, and speed PID modules. `SYSTEM/` provides timing and UART helpers. `CORE/` and `STM32F10x_FWLIB/` contain startup and vendor code. See `README.md` and `encoder_wiring.png` for board wiring.

## Build and Development

Open `USER/LineFollow_FireExpansion.uvprojx` in Keil µVision. Select `Tb6612demo` with Arm Compiler 5.06 update 7 and the STM32F1xx device pack. From PowerShell, set `$uv4` to the path of `UV4.exe` and build from the repository root.

```powershell
& $uv4 -b USER/LineFollow_FireExpansion.uvprojx -t Tb6612demo
```

The build produces `OBJ/Minibalance.hex`, the tracked firmware image. Keep intermediate objects, listings, and per-user debugger settings out of commits. Before flashing a competition build, confirm `MOTOR_TEST` is `0`.

## Coding Style

Use four spaces and place opening braces on separate lines. Follow module prefixes for public functions, such as `LineFollow_Update` and `SpeedPID_Update`, and use uppercase names for tuning constants. Preserve explicit units in names, including `_q8` for Q8 wheel-speed values. Update the README when pin assignments or tuning defaults change.

## Testing

Run the assertion-based replay from a Visual Studio Developer Command Prompt at the repository root. Extend the `replay_*` cases when changing steering or recovery behavior.

```bat
cl /nologo /W4 /WX /TC /FoOBJ\ /Fe:OBJ\line_follow_replay.exe validation\line_follow_replay.c USER\line_follow.c HAREWER\PID\pid.c
OBJ\line_follow_replay.exe
```

For hardware changes, raise the wheels before pressing `PB15`. Check encoder direction and sensor readings, then verify straight tracking, gaps between probes, turns, and stopping after sustained line loss.

## Commits and Pull Requests

Use `dev-fz` for ongoing line-following work. Recent commits use short Chinese subjects, sometimes with a `fix:` prefix. In pull requests, describe the behavior change, list any wiring or tuning changes, and include build, replay, and hardware results where applicable.
