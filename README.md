# LEGO 42160 Drive-by-Wire Gateway

> Raspberry Pi Pico W firmware that turns the LEGO Technic 42160 Audi RS Q e-tron into a drive-by-wire car controlled by ArduPilot Rover, over BLE with LEGO Wireless Protocol 3.

<p align="center">
  <img src="docs/media/car-and-transmitter.jpg" alt="LEGO 42160 with the Pico W gateway installed, next to the RC transmitter" width="720">
</p>

**Contents:** [Status](#status) · [Overview](#overview) · [Quick start](#quick-start) · [Documentation](#documentation) · [Repository layout](#repository-layout) · [Safety](#safety) · [License and credits](#license-and-credits)

## Status

Updated: 2026-12.

| Item | Status | Verified |
|---|---|---|
| Firmware v1.0 (November 2026), first official release | done | tested on the car under manual RC through ArduPilot ([demo](#demo)) |
| Safety gating (enable, stale PWM, out-of-range pulses) | done | safety test in [03](docs/03-first-run-and-calibration.md#first-run-and-safety-test) |
| Hub behaviour when the Pico loses power | to check on each setup | the Pico cannot send a stop without a BLE link |
| Automatic steering calibration, closed-loop speed, autonomy | planned | [06. Roadmap](docs/06-roadmap.md) |

## Overview

A **Raspberry Pi Pico W** reads PWM outputs from an ArduPilot flight controller and drives the LEGO Technic Hub over BLE using the **LEGO Wireless Protocol 3 (LWP3)**. The gateway enforces safety gating, so the car can run under manual RC or a full autonomous stack.

```
[Matek F405 Mini / ArduPilot Rover]
        │ PWM: throttle, steering, enable (deadman)
        ▼
[Raspberry Pi Pico W]  ── PWM capture · safety gating · BLE central
        │ BLE / LWP3
        ▼
[LEGO Technic Hub]
   ├─ Port A/B: drive motors      (StartPower)
   └─ Port D:   steering motor    (GotoAbsolutePosition → servo-like, auto-centering)
```

- **Servo-style, auto-centering steering:** the steering motor is driven to absolute angles, with gear-ratio compensation (~6:1) and a soft angle limit that keeps it off the mechanical end-stop.
- **Stable BLE link:** the control loop runs inside the BTstack run loop, commands are sent only when they change (plus a 300 ms refresh), and the link uses a 2 s supervision timeout.
- **Self-recovery:** every connection step has an 8 s timeout and rescans on failure; a dropped link reconnects automatically; a 1 s hardware watchdog reboots the Pico if it hangs.
- **Safety gating:** stops the car and centres the steering when the enable switch is off, a PWM signal is lost, or a pulse is out of range.
- **Diagnostics:** a USB serial log with a status line every second, hub battery level, low-voltage/high-current alerts, and decoded disconnect reasons.

### Demo

Driving under manual RC through ArduPilot:

<p align="center">
  <a href="docs/media/demo.mp4"><img src="docs/media/demo.gif" alt="LEGO 42160 driving and steering under RC control" width="480"></a>
  <br>
  <sub>11-second preview. Click it or open <a href="docs/media/demo.mp4"><code>docs/media/demo.mp4</code></a> for the full 30-second clip.</sub>
</p>

<p align="center">
  <img src="docs/media/car.jpg" alt="Close-up of the car with the Pico W mounted in the cabin" width="560">
  <br>
  <sub>The Pico W gateway mounted in the cabin.</sub>
</p>

## Quick start

### Hardware and wiring

| Item | Notes |
|---|---|
| LEGO 42160 + Technic Hub | Hub powered by its own AA pack |
| Matek F405 Mini | ArduPilot **Rover** firmware; powered separately |
| Raspberry Pi Pico W | Powered from USB or a 5 V rail (VSYS) |
| 3 signal wires + 1 GND wire | **Common ground between Matek and Pico is required** |
| Micro-USB cable | For uploading firmware and reading the log |

| Matek output | Signal | Pico pin |
|---|---|---|
| S1 | Throttle | GP2 (physical pin 4) |
| S2 | Steering | GP3 (physical pin 5) |
| S3 | Enable (deadman) | GP4 (physical pin 6) |
| GND | Ground | any GND pin (e.g. physical pin 3) |

There is no wired connection to the LEGO hub; the link is BLE only. The Pico's inputs are 3.3 V: F405 PWM outputs are fine, a 5 V signal source is not.

### Build, upload, run

Install CMake, the ARM GCC cross-compiler and Pico SDK 2.2.x first ([01](docs/01-build-and-upload.md#install-the-build-tools)), and set `HUB_ADDR` in `src/lego_dbw_system.c` to your hub's MAC ([01](docs/01-build-and-upload.md#set-your-hubs-address)).

```bash
export PICO_SDK_PATH=~/pico/pico-sdk

cmake -S . -B build
cmake --build build -j

# upload: hold BOOTSEL, plug in USB, copy the file to the RPI-RP2 drive
cp build/lego_dbw.uf2 /media/$USER/RPI-RP2/      # Linux
# or: picotool load -fx build/lego_dbw.uf2

screen /dev/ttyACM0 115200                        # serial log; Ctrl-A then K to quit
```

Set the ArduPilot outputs ([02](docs/02-ardupilot.md)), then: centre the wheels → hub on → Pico on → wait for `[BLE] READY` → flip the enable switch → drive. Do the [safety test](docs/03-first-run-and-calibration.md#first-run-and-safety-test) with the wheels off the ground first.

## Documentation

| # | Document | Contents |
|---|---|---|
| 01 | [Build and upload](docs/01-build-and-upload.md) | build tools (VS Code or command line), hub address, build, upload, serial log |
| 02 | [ArduPilot setup](docs/02-ardupilot.md) | `SERVOx_FUNCTION`, enable channel, `SERVO_RC_FS_MSK` |
| 03 | [First run and calibration](docs/03-first-run-and-calibration.md) | first run, safety test, steering centre and end-stop limit, safety behaviour |
| 04 | [Configuration](docs/04-configuration.md) | every tunable in the firmware with defaults |
| 05 | [Troubleshooting](docs/05-troubleshooting.md) | build/upload problems, connection problems, disconnect reason codes |
| 06 | [Roadmap](docs/06-roadmap.md) | steering, drive, gateway and autonomy plans |

## Repository layout

```
├── src/lego_dbw_system.c     firmware (single file)
├── config/btstack_config.h   BTstack options
├── CMakeLists.txt            build definition
├── pico_sdk_import.cmake     standard SDK locator
└── docs/                     numbered guides; media/ holds photos and the demo video
```

## Safety

- The gateway commands **throttle 0 and steering centre** when the enable PWM is below 1600 µs or stale, the throttle or steering PWM is stale (> 250 ms), or a pulse is outside 800–2200 µs.
- When the BLE link is down the gateway cannot send anything; what the car does then depends on the hub firmware. Check it with the power-loss test in [03](docs/03-first-run-and-calibration.md#first-run-and-safety-test).
- Set `SERVO_RC_FS_MSK` so the enable output drops to neutral on RC loss ([02](docs/02-ardupilot.md)).
- Centre the wheels by hand before switching the hub on, and keep the steering limit below the mechanical end-stop: stalling there can brown out and reset the hub ([03](docs/03-first-run-and-calibration.md#steering-calibration)).
- Run the first test after any firmware change on a stand, wheels off the ground.

## License and credits

No license file yet. Built on the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) and its bundled BTstack, and on LEGO's published [Wireless Protocol 3.0](https://lego.github.io/lego-ble-wireless-protocol-docs/). LEGO and Technic are trademarks of the LEGO Group, which does not sponsor or endorse this project.

## Author

Phạm Hoàng Sơn ([@kalhe85](https://github.com/kalhe85))
