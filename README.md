# UNIT Pulsar ESP32-C6 + Adafruit BNO08x (I2C) + SSD1306 OLED

Interactive Arduino project for the **UNIT Pulsar ESP32-C6** that uses an **Adafruit BNO08x 9-DOF IMU** over I2C and an **SSD1306 OLED** display to **explain and demonstrate the BNO08x's on-chip sensor-fusion capabilities live**.

## What the OLED App Shows (9 Interactive Pages)

By default, the app opens and **stays on Page 1 (`LIVE MOTION`)**, showing a real-time 3D rotating wireframe model of the IMU alongside live movement status and motion energy. Press the onboard button to explore the remaining pages:

| Page | Title | BNO08x Capability Demonstrated | Visual / Data on OLED |
| --- | --- | --- | --- |
| 1/9 | `LIVE MOTION` *(Default)* | Real-time 3D motion & attitude visualizer | 3D quaternion-rotated wireframe IMU board with front pointer & `+Z` top pin, live state (`LEVEL`/`TILTED`/`MOVING`/`SPINNING`/`SHAKE!`), Yaw/Pitch/Roll, and peak-hold motion energy bar |
| 2/9 | `BNO08x 9-DOF` | On-chip ARM Cortex-M0 sensor hub architecture | I2C address (`0x4A`/`0x4B`), SH-2 firmware version, active I2C bus, event rate (Hz) |
| 3/9 | `ORIENTATION` | `SH2_ROTATION_VECTOR` fused 3D attitude | Live Yaw / Pitch / Roll (`deg`), accuracy bars, and a 2D bubble-level tilt horizon |
| 4/9 | `QUATERNION` | Gimbal-lock-free 3D orientation quaternion | Live `W(r), X(i), Y(j), Z(k)` and estimated heading error (`±deg`) |
| 5/9 | `LINEAR ACCEL` | `SH2_LINEAR_ACCELERATION` (gravity subtracted) | Live X/Y/Z `m/s²` bidirectional bar meters + total motion magnitude `\|a\|` |
| 6/9 | `GRAVITY VEC` | `SH2_GRAVITY` (isolated 1g Earth vector) | Live X/Y/Z `m/s²` bars, `g` magnitude, and detected board face (`FLAT UP`, `INVERTED`, etc.) |
| 7/9 | `GYROSCOPE` | `SH2_GYROSCOPE_CALIBRATED` (bias-compensated) | Live X/Y/Z angular rate (`deg/s`) bidirectional bar meters + calibration status |
| 8/9 | `COMPASS MAG` | `SH2_MAGNETIC_FIELD_CALIBRATED` + tilt-comp heading | Live X/Y/Z `uT`, heading + cardinal direction, and rotating compass needle |
| 9/9 | `SMART HUB` | On-chip motion AI & hardware gesture detectors | Stability (`ON TABLE`/`STATIONARY`/`IN MOTION`), Activity Classifier (`%`), Step Counter, and live `SHAKE` / `TAP` alert banner |

## Hardware Wiring

The sketch **automatically probes the Qwiic bus first**, and falls back to the **Nano header I2C pins** if nothing responds on Qwiic (configurable in `config.h`).

### Option A — Qwiic / STEMMA QT (Recommended, solderless)
Connect the **Adafruit BNO08x** directly to the Pulsar ESP32-C6's onboard 4-pin Qwiic port (`GPIO 6 = SDA`, `GPIO 7 = SCL`), and daisy-chain or parallel-connect the **SSD1306 OLED** on the same I2C bus:

| Signal | UNIT Pulsar ESP32-C6 | Adafruit BNO08x (I2C) | SSD1306 OLED (I2C) |
| --- | --- | --- | --- |
| **3.3V** | `3V3` / Qwiic Red | `VIN` / `3Vo` (STEMMA QT) | `VCC` |
| **GND** | `GND` / Qwiic Black | `GND` | `GND` |
| **SDA** | `Qwiic SDA` (`D13` / `GPIO 6`) | `SDA` (Blue) | `SDA` |
| **SCL** | `Qwiic SCL` (`D11` / `GPIO 7`) | `SCL` (Yellow) | `SCL` |

### Option B — Arduino Nano Header Pins
If you wire both modules on a breadboard using the Pulsar's standard Nano I2C header pins:

| Signal | UNIT Pulsar ESP32-C6 | Adafruit BNO08x (I2C) | SSD1306 OLED (I2C) |
| --- | --- | --- | --- |
| **3.3V** | `3V3` | `VIN` | `VCC` |
| **GND** | `GND` | `GND` | `GND` |
| **SDA** | `A4` (`GPIO 22`) | `SDA` | `SDA` |
| **SCL** | `A5` (`GPIO 23`) | `SCL` | `SCL` |

> **Important BNO08x I2C Notes:**
> - Leave `PS0` and `PS1` open/LOW on the Adafruit BNO08x breakout (default I2C mode, address `0x4A`, or `0x4B` if `DI` is pulled high).
> - Both the `Wire` peripheral and `Adafruit_SSD1306` are locked to **100 kHz** (`I2C_CLOCK_HZ` in `config.h`) for stable BNO08x clock stretching on ESP32-C6.
> - If you use a **128×32** SSD1306 instead of **128×64**, change `#define OLED_HEIGHT 32` in `config.h`.

## Controls & Feedback

- **User Buttons (`INPUT_PULLUP`, wired to GND)**:
  - **GPIO 21 (`D7`)**: Previous page (pauses Auto-Cycle).
  - **GPIO 20 (`D6`)**: Next page (pauses Auto-Cycle).
  - **GPIO 1 (`A1` / `D15`)**: Short press jumps Home to `LIVE MOTION` (or toggles Auto-Cycle if already on `LIVE MOTION`); long press (`> 0.7 s`) toggles **Auto-Cycle** from any page.
- **Onboard WS2812 RGB LED (`RGB_BUILTIN`, `D2` / `GPIO 8`)**:
  - **Blinking Red**: BNO08x not detected on I2C (OLED shows live bus scan & retry countdown).
  - **Green**: `ON TABLE` / `STATIONARY`.
  - **Cyan**: `STABLE` (held steady).
  - **Amber**: `IN MOTION`.
  - **Magenta flash**: `SHAKE` or `TAP` detected.
- **USB Serial Monitor (`SerialUSB` @ `115200 baud`)**:
  - Works over USB-C out of the box regardless of whether **USB CDC On Boot** is `Disabled` (default) or `Enabled`.
  - Streams a 1 Hz status line automatically; send `l` to pause/resume live telemetry.
  - `n` / `p`: Next / Previous page
  - `1`–`9`: Jump directly to a page (`1` = `LIVE MOTION`)
  - `a`: Toggle Auto-Cycle
  - `l`: Toggle 1 Hz live Serial telemetry
  - `s`: Scan I2C bus
  - `r`: Re-initialize BNO08x
  - `h`: Show help

## Building & Flashing in Arduino IDE

1. Open `imuc6.ino` in **Arduino IDE**.
2. Select Board: **Tools → Board → Uelectronics ESP32 → PULSAR ESP32-C6**.
3. Ensure these libraries are installed (via Library Manager):
   - `Adafruit BNO08x`
   - `Adafruit SSD1306`
   - `Adafruit GFX Library`
   - `Adafruit BusIO`
5. Select your Pulsar COM port and click **Upload**.
