# introbot-esp

Firmware for a small obstacle-avoiding robot built on an **ESP32**, using ESP-IDF.

It has two driving modes, switchable at runtime from a web UI:

- **Manual**: drive from a phone or browser on your home network. This is the mode at power-up, so the robot stays still until someone drives it.
- **Autonomous**: the robot drives forward. A servo-mounted HC-SR04 ultrasonic sensor watches ahead. When something comes within 50 cm, the robot backs up, sweeps the sensor left and right, turns toward the more open side, and carries on.

Wi-Fi credentials are provisioned over BLE with Espressif's **ESP BLE Provisioning** app ([Android](https://play.google.com/store/apps/details?id=com.espressif.provble) / [iOS](https://apps.apple.com/app/esp-ble-provisioning/id1473590141)).

Motor direction is not wired directly to the ESP32 — all eight direction bits are pushed out through a 74HC595 shift register, which keeps the GPIO count down.

## Hardware

| Component | Purpose |
| --- | --- |
| ESP32 dev board | Controller |
| 2 × dual H-bridge motor driver | One per side, two motors each (4WD) |
| 74HC595 shift register | Carries the 8 motor-direction bits |
| HC-SR04 | Ultrasonic distance sensor |
| SG90-class servo | Pans the ultrasonic sensor |

### Pin map

Every connection is a `#define` in [`main/pins.h`](main/pins.h). Change wiring there and nowhere else. GPIO0 (the on-board BOOT button) is read at reset to trigger re-provisioning.

| Signal | GPIO | Notes |
| --- | --- | --- |
| `LF_PWM` / `LR_PWM` | 21 / 22 | Left front / rear motor speed |
| `RF_PWM` / `RR_PWM` | 18 / 19 | Right front / rear motor speed |
| `LEFT_EN` / `RIGHT_EN` | 14 / 13 | Motor driver enable (per side) |
| `SR_DATA` | 33 | 74HC595 serial data |
| `SR_CLOCK` | 25 | 74HC595 shift clock |
| `SR_LATCH` | 26 | 74HC595 storage latch |
| `SR_OE` | 27 | 74HC595 output enable (active low) |
| `USS_TRIG` | 4 | HC-SR04 trigger |
| `USS_ECHO` | 23 | HC-SR04 echo |
| `SERVO_GPIO` | 32 | Servo signal (LEDC, 50 Hz, 700–2200 µs) |

Speed is set by 20 kHz LEDC PWM on the four `*_PWM` pins (LEDC timer 1, channels 1–4). The servo uses timer 0 / channel 0. The enable pins plus `SR_OE` act as the on/off gate.

### Shift register bit mapping

```
bit 0 -> LEFT AIN1    bit 4 -> RIGHT AIN2
bit 1 -> LEFT AIN2    bit 5 -> RIGHT AIN1
bit 2 -> LEFT BIN1    bit 6 -> RIGHT BIN1
bit 3 -> LEFT BIN2    bit 7 -> RIGHT BIN2
```

Bytes are clocked out MSB-first. `forward()`, `turn_left()`, and `turn_right()` are just named bit patterns over this byte.

## Installing ESP-IDF

This project targets **ESP-IDF v6.0.2** for the `esp32` target. Follow the [official getting-started guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/index.html), or use the manual install below.

Install the prerequisites first (Arch / Manjaro shown; see the guide for other distros):

```bash
sudo pacman -S --needed gcc git make flex bison gperf python cmake ninja ccache dfu-util libusb
```

Then clone and install the toolchain:

```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v6.0.2 --recursive https://github.com/espressif/esp-idf.git
cd ~/esp/esp-idf
./install.sh esp32
```

`install.sh` downloads the Xtensa toolchain and creates a Python virtual environment; expect it to pull down several hundred MB.

### Activating the environment

ESP-IDF is not on your `PATH` by default — **every new shell** needs it activated:

```bash
. ~/esp/esp-idf/export.sh
```

Without this, `idf.py` won't be found and `$IDF_PATH` (required by the top-level `CMakeLists.txt`) will be empty.

> **If ESP-IDF was installed with the ESP-IDF Installation Manager (EIM)** rather than the script above, use its generated activation script instead — for example `. ~/.espressif/tools/activate_idf_v6.0.2.sh`. Running `export.sh` against an EIM install fails with a *"virtual environment not found — please run the install script"* error, because EIM places the venv under `~/.espressif/tools/python/` rather than where `export.sh` expects it. That error does **not** mean the toolchain is broken.

## Building

```bash
idf.py build
```

The target is fixed to `esp32` in the checked-in `sdkconfig`. Output lands in `build/introbot.bin`.

If CMake or the component graph gets into a stale state — for instance after renaming a source file — clear it out:

```bash
idf.py fullclean && idf.py build
```

## Flashing and monitoring

Connect the board over USB and find its port (`/dev/ttyUSB0` and `/dev/ttyACM0` are typical on Linux, `COM3` on Windows):

```bash
ls /dev/ttyUSB* /dev/ttyACM*
```

Then flash and open the serial monitor in one step:

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Press **Ctrl-]** to exit the monitor. To watch the logs without reflashing, use `idf.py -p /dev/ttyUSB0 monitor`.

The console runs at 115200 baud. On boot you should see `MAIN: app started`, `OBSTACLE_SENSOR: servo centred on GPIO32`, the mode manager starting `manual`, and then `WIFI_PROV` messages.

## Wi-Fi provisioning and the web UI

**First boot:** with no Wi-Fi credentials stored, the robot advertises over BLE as `PROV_xxxxxx`, where the suffix is the end of its MAC address. The serial log prints the exact name.

1. Open the ESP BLE Provisioning app and tap *Provision Device*. Choose *I don't have a QR code* and pick `PROV_xxxxxx`.
2. When the app asks for a proof of possession, enter the password (default `introbot`). The username is `wifiprov`, which the app fills in for you.
3. Pick your home network and enter its password. The robot joins and saves the credentials in NVS. On later boots it reconnects on its own.

Change the password (and the hostname) under `idf.py menuconfig` → **IntroBot**. Please change it from the default.

**Re-provisioning:** hold the **BOOT** button while pressing **EN/RESET**. The stored credentials are wiped and BLE provisioning starts again.

**Driving:** browse to `http://introbot.local/`, or to the IP address printed in the serial log if your device doesn't resolve mDNS (older Android). The page has a Manual / Autonomous switch, a hold-to-drive D-pad and a speed slider. You can also use arrow keys or WASD, with space to stop. The robot only drives while a button is held. If commands stop arriving for 500 ms (`INTROBOT_MANUAL_DEADMAN_MS`), the firmware stops the motors, so a dropped connection or a closed tab never leaves it running.

## Architecture

```
            ┌──────────────┐  "m <mode>"   ┌──────────────┐
 browser ──▶│  web_server  │──────────────▶│ mode_manager │── start/stop ──┐
   (WS)     └──────┬───────┘               └──────────────┘                │
                   │ "d <cmd> <speed>"                                      ▼
                   ▼                                   ┌────────────┐  ┌─────────────────┐
            ┌──────────────┐                           │ autonomous │──│ obstacle_sensor │
            │ mode_manual  │                           └─────┬──────┘  │ (servo + HC-SR04)│
            └──────┬───────┘                                 │         └─────────────────┘
                   └──────────────┬──────────────────────────┘
                                  ▼
                       vehicle_driver_t  (hbridge_driver: 74HC595 + LEDC PWM)
```

- **`vehicle_driver_t`** ([`driver.h`](main/driver.h)) is the motion interface (forward/backward/turn/stop/speed). Modes only touch motors through it.
- **`drive_mode_t`** ([`drive_mode.h`](main/drive_mode.h)) is what every mode implements: `start(driver)` and a blocking `stop()`. The mode manager ensures only one mode owns the driver at a time.
- To add a mode, implement `drive_mode_t`, add an id to `drive_mode_id_t` in `mode_manager.h`, register it in `main.c`, and add a button with its `name` to `main/web/index.html`.

The WebSocket protocol is documented in [`main/web_server.h`](main/web_server.h).

**Permission denied on the serial port?** Your user needs to be in the group that owns the device — `uucp` on Arch/Manjaro, `dialout` on Debian/Ubuntu:

```bash
sudo usermod -aG uucp $USER
```

Log out and back in for the group change to apply.

**Upload failures:** check the USB cable is a data cable rather than charge-only, and try holding the BOOT button while flashing starts. If it still fails, lower `CONFIG_ESPTOOLPY_FLASHSIZE`-adjacent baud settings via `idf.py menuconfig`.

## Project layout

```
CMakeLists.txt          Top-level project definition (project name: introbot)
sdkconfig               Checked-in build configuration (target: esp32, 2MB flash)
partitions.csv          Single 1.9MB app partition (Wi-Fi + BLE + HTTP needs > 1MB)
sdkconfig.defaults      The non-default config this project relies on
main/
├── CMakeLists.txt      Component registration and dependency list
├── idf_component.yml   External dependencies (servo, network_provisioning, mdns)
├── Kconfig.projbuild   menuconfig → IntroBot: provisioning password, hostname, dead-man
├── main.c              Wires driver, modes, Wi-Fi and web server together
├── pins.h              All GPIO assignments
├── driver.h            vehicle_driver_t interface
├── hbridge_driver.c    vehicle_driver_t over 74HC595 + LEDC
├── obstacle_sensor.c   Servo + HC-SR04 (used by autonomous mode)
├── drive_mode.h        drive_mode_t interface
├── mode_manager.c      Registers modes, switches between them
├── mode_autonomous.c   Obstacle-avoidance mode
├── mode_manual.c       Remote-control mode with dead-man stop
├── wifi_prov.c         NVS, Wi-Fi STA, BLE provisioning, mDNS
├── web_server.c        HTTP + WebSocket server
└── web/index.html      Control UI (embedded in the firmware)
managed_components/     Fetched from the ESP Component Registry — do not edit
```

The top-level `CMakeLists.txt` sets `MINIMAL_BUILD ON`, so only `main` and its declared dependencies compile. **A new ESP-IDF API will not link until its component is added to `REQUIRES` / `PRIV_REQUIRES` in `main/CMakeLists.txt`** — that is the most common build failure in this project.

External components are declared in `main/idf_component.yml` and pinned in `dependencies.lock`; `managed_components/` is regenerated from that manifest.