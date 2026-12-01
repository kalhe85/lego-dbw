# 05. Troubleshooting

Log format: [01. Build and upload §Watch the serial log](01-build-and-upload.md#watch-the-serial-log).

## Troubleshooting

### Upload and build

| Symptom | Fix |
|---|---|
| No `RPI-RP2` drive appears | Hold BOOTSEL *before* plugging in. Try another cable: many micro-USB cables are charge-only |
| `pico/stdio_usb.h` / `btstack.h` not found | SDK submodules missing: run `git submodule update --init` in the SDK folder |
| `PICO_SDK_PATH` not set | `export PICO_SDK_PATH=~/pico/pico-sdk`, then delete `build/` and run CMake again |
| No serial port after upload | Wait a few seconds; check Device Manager / `ls /dev/ttyACM*`. If still nothing, the firmware may have crashed: re-upload with BOOTSEL |
| `picotool` permission denied (Linux) | Use `sudo`, or install picotool's udev rules |

### Connection

| Symptom | Likely cause |
|---|---|
| Stuck at `[BLE] scanning...` | Hub is off, `HUB_ADDR` is wrong, or the LEGO app on a phone is connected to the hub |
| `setup timeout` repeated | Weak signal or hub busy; move the Pico closer, restart the hub once |
| `[DBG]` shows `(stale)` on a channel | Wire not connected, **no common ground**, or ArduPilot output not configured/armed |
| `armed=0` with all channels fresh | Enable switch is low (≤ 1600 µs) |
| Steering not centred | Wheels were not centred when the hub was switched on ([03. Steering calibration](03-first-run-and-calibration.md#steering-calibration)) |

### Disconnect reason codes

When the link drops, the log prints a reason code:

| Reason | Meaning | Where to look |
|---|---|---|
| `0x08` | Connection timeout | RF, or the hub reset: check for `LOW VOLTAGE` / `HIGH CURRENT` alerts just before. Try fresh batteries and a lower steering limit |
| `0x13` | Remote user terminated | Hub closed the link (error, battery, button pressed) |
| `0x3E` | Failed to establish | Connection attempt failed; it retries automatically |
| `[BOOT] ... WATCHDOG` | Pico was hung | Report it with the log |

A steadily rising `drop` counter means commands are produced faster than the link accepts them.
