# introbot-esp

Firmware for a small obstacle-avoiding robot built on an **ESP32**, using ESP-IDF.

The robot drives forward continuously. A servo-mounted HC-SR04 ultrasonic sensor watches ahead; when something comes within 30 cm, the robot sweeps the sensor left and right, compares the two readings, turns toward whichever side is more open, and resumes driving.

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

Every connection is a `#define` at the top of [`main/main.c`](main/main.c) — change wiring there and nowhere else.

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

Speed is not currently modulated: the four `*_PWM` pins are driven statically high (full speed), and the enable pins plus `SR_OE` act as the on/off gate.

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

The console runs at 115200 baud. On boot you should see log lines tagged `ROBOT` — `app started`, `levels set`, `servo centred on GPIO32`, then a running commentary of the direction changes.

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
main/
├── CMakeLists.txt      Component registration and dependency list
├── idf_component.yml   External dependencies (espressif/servo)
└── main.c              All firmware logic
managed_components/     Fetched from the ESP Component Registry — do not edit
```

The top-level `CMakeLists.txt` sets `MINIMAL_BUILD ON`, so only `main` and its declared dependencies compile. **A new ESP-IDF API will not link until its component is added to `REQUIRES` / `PRIV_REQUIRES` in `main/CMakeLists.txt`** — that is the most common build failure in this project.

External components are declared in `main/idf_component.yml` and pinned in `dependencies.lock`; `managed_components/` is regenerated from that manifest.