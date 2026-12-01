# 01. Build and upload the firmware

Hardware and wiring: [README](../README.md#hardware-and-wiring) · Next: [02. ArduPilot setup](02-ardupilot.md).

## Install the build tools

You need three things: **CMake**, the **ARM GCC cross-compiler**, and the **Pico SDK 2.2.x** (with its submodules). Pick one of the options below.

### Option A: VS Code + Raspberry Pi Pico extension (easiest, all OSes)

1. Install [VS Code](https://code.visualstudio.com/).
2. Install the extension **"Raspberry Pi Pico"** (publisher: Raspberry Pi).
3. Open this repository folder in VS Code. When the extension offers to import the project, choose **SDK version 2.2.0** and board **pico_w**.
4. The extension downloads the SDK, compiler, CMake, Ninja and picotool for you. Use its **Compile Project** and **Run Project** buttons instead of the build and upload sections below.

If you use this option, skip to [Set your hub's address](#set-your-hubs-address).

### Option B: Command line on Linux (Ubuntu / Debian / WSL2)

```bash
sudo apt update
sudo apt install -y git cmake build-essential python3 \
    gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib \
    libusb-1.0-0-dev pkg-config
```

### Option B: Command line on macOS

```bash
brew install cmake libusb pkg-config
brew install --cask gcc-arm-embedded
```

### Get the Pico SDK (Option B only)

```bash
mkdir -p ~/pico && cd ~/pico
git clone -b 2.2.0 https://github.com/raspberrypi/pico-sdk.git
cd pico-sdk
git submodule update --init      # pulls btstack, cyw43-driver, tinyusb, lwip, ...
```

Tell CMake where the SDK is. Add this to `~/.bashrc` (or `~/.zshrc` on macOS) so you don't have to repeat it:

```bash
export PICO_SDK_PATH=~/pico/pico-sdk
```

> Missing submodules are the most common build failure. If you see `pico/stdio_usb.h: No such file` or `btstack.h: No such file`, run `git submodule update --init` inside the SDK folder again.

## Set your hub's address

The firmware connects to **one specific hub**, identified by its Bluetooth MAC address. Edit this line near the top of `src/lego_dbw_system.c`:

```c
static const bd_addr_t HUB_ADDR = { 0x90, 0x84, 0x2B, 0x7F, 0xD4, 0x40 };   // 90:84:2B:7F:D4:40
```

If you are using the same hub, leave it as is. To find the address of a different hub, use either method:

- **Phone app:** install **nRF Connect** (Android/iOS), turn the hub on (LED blinking), scan, and look for a device named **"Technic Hub"**. The address is shown under the name.
- **From the Pico itself:** set `#define DEBUG_PRINT_ADV_REPORTS 1`, build and upload, then read the `[ADV]` lines in the serial log. Set it back to `0` afterwards.

> **Close the LEGO Control+ / Powered Up app on your phone.** The hub accepts only one connection; if the phone is connected, the Pico can never reach it.

## Build the firmware

From the repository folder:

```bash
cmake -S . -B build
cmake --build build -j
```

The first build takes several minutes: it also builds `picotool` and `pioasm` from source (this needs internet access and a normal host C/C++ compiler). Later builds take seconds.

The result is **`build/lego_dbw.uf2`**. This is the file you upload.

If you change only the `.c` file, re-running `cmake --build build -j` is enough. If you change `CMakeLists.txt`, or the build behaves strangely, delete the `build` folder and run both commands again.

Build notes:
- BLE only: the project defines `CYW43_LWIP=0`, so no lwIP/WiFi stack is pulled in.
- `config/btstack_config.h` enables `ENABLE_LE_PERIPHERAL` in addition to `ENABLE_LE_CENTRAL`. The peripheral role is unused, but BTstack's `hci.c` in SDK 2.2 does not compile without it.

## Upload the firmware to the Pico W

### Method 1: Drag and drop (always works)

1. **Unplug** the Pico W from USB.
2. **Hold down the white BOOTSEL button** on the Pico W.
3. **Plug in** the USB cable while still holding the button. Release after one second.
4. A USB drive named **`RPI-RP2`** appears on your computer.
5. **Copy `build/lego_dbw.uf2` onto that drive.**
6. The drive disappears by itself and the Pico reboots into the new firmware. That is normal, not an error.

On WSL2, copy the file from Windows Explorer: the build folder is reachable at `\\wsl$\<distro>\home\<user>\...`.

### Method 2: picotool (no button press after the first upload)

Once this firmware is running, picotool can reboot the Pico into upload mode over USB by itself:

```bash
picotool load -fx build/lego_dbw.uf2
# -f: force the running Pico into BOOTSEL mode, -x: start the program after loading
```

`picotool` was built during the first build. If it is not on your PATH, find it under `build/_deps/picotool/`. On Linux, use `sudo` or install the udev rules from the picotool repository if you get a permission error.

### Method 3: VS Code extension

Click **Run Project** in the extension's side panel (Pico must be connected; it uses picotool).

## Watch the serial log

The firmware prints its log over USB as a virtual serial port (any baud rate works; 115200 is conventional).

| OS | Port | Command |
|---|---|---|
| Linux / WSL | `/dev/ttyACM0` | `screen /dev/ttyACM0 115200` (quit: Ctrl-A, then K, then Y) or `minicom -D /dev/ttyACM0` |
| macOS | `/dev/tty.usbmodem*` | `screen /dev/tty.usbmodem* 115200` |
| Windows | `COMx` (see Device Manager) | PuTTY (Serial, COMx, 115200), or the **Serial Monitor** extension in VS Code |

After boot the firmware waits up to 5 seconds for a serial monitor before continuing, so open the monitor quickly if you want to see the first lines.

A healthy start looks like this:

```
=== LEGO DBW Pico W v1.0 ===
[BLE] scanning...
[BLE] hub seen rssi=-58 -> connect
[BLE] connecting to 90:84:2B:7F:D4:40...
[BLE] connected handle=0x0040 interval=24 x1.25ms
[GATT] discover all primary services...
[GATT] 4 services
[GATT] selected (LEGO UUID): write=0x000e (WO_RESP) notify=0x000e
[BLE] READY
[HUB] port 0x00 attached io_type=0x002e
[HUB] battery 87%
[DBG] ble=1 st=6 | thr=1500 str=1500 en=1900 | armed=1 | thr_cmd=0 steer=0mdeg | tx ok=12 drop=0
```

The exact numbers (handles, RSSI, io types) will differ. What matters is reaching `[BLE] READY`, followed by a `[DBG]` line every second.

How to read the `[DBG]` line:
- `ble=1` means connected and ready.
- `thr`, `str` and `en` are the measured pulse widths in µs. `(stale)` means no valid signal on that pin.
- `armed=1` means all three signals are fresh and enable is above 1600 µs.
- `tx ok` / `drop` count the commands accepted and rejected by the BLE stack.
