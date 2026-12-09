/*
 * UNIT Pulsar ESP32-C6 + Adafruit BNO08x (I2C) + SSD1306 OLED
 * Interactive BNO08x IMU Functionality Explorer
 *
 * Showcases the BNO08x on-chip SH-2 sensor-fusion capabilities live on an
 * SSD1306 OLED display, with plain-English descriptions, graphics, and
 * real-time telemetry across 9 pages:
 *   1. Live Motion (Default — real-time 3D rotating IMU board + motion meter)
 *   2. BNO08x 9-DOF Overview (firmware, I2C bus, event rate)
 *   3. 3D Orientation (Yaw/Pitch/Roll + live 2D bubble tilt horizon)
 *   4. Quaternion (gimbal-lock-free W/X/Y/Z + accuracy estimate)
 *   5. Linear Acceleration (gravity-subtracted motion + bar meters)
 *   6. Gravity Vector (isolated 1g Earth vector + board posture)
 *   7. Calibrated Gyroscope (angular rate in deg/s + bar meters)
 *   8. Calibrated Magnetometer / Compass (uT + live compass rose needle)
 *   9. Smart Motion Hub (Stability, Activity AI, Step Counter, Shake/Tap)
 *
 * Hardware Controls (UNIT Pulsar ESP32-C6, INPUT_PULLUP active LOW):
 *   - GPIO 21 (D7)    : Previous OLED page (pauses Auto-Cycle)
 *   - GPIO 20 (D6)    : Next OLED page (pauses Auto-Cycle)
 *   - GPIO 1  (A1/D15): Short = Home (Live Motion) / toggle Auto if on Home
 *                       Hold (>0.7s) = Toggle Auto-Cycle (5s/page)
 *   - USB Serial Monitor (115200 baud): 'n','p','1'-'9','a','l','s','r','h'
 */

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "imu_manager.h"
#include "oled_ui.h"

#if !(defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT)
HWCDC SerialUSB;
#endif

static ImuManager g_imu;
static OledUi g_oled;
static BusInfo g_bus;
static bool g_i2cReady = false;

static OledPage g_currentPage = OledPage::LiveMotion;
static bool g_autoCycle = false; // Stay on real-time 3D Live Motion page by default
static bool g_liveSerialLog = true;

static uint32_t g_lastOledUpdateMs = 0;
static uint32_t g_lastPageSwitchMs = 0;
static uint32_t g_lastImuRetryMs = 0;
static uint32_t g_lastSerialLogMs = 0;

// Debounce & press state for the 3 INPUT_PULLUP buttons (GPIO 21, 20, 1)
enum class ButtonEvent : uint8_t { None, ShortPress, LongPress };

struct ButtonState {
  uint8_t pin;
  bool prevRaw;
  bool stable;
  uint32_t debounceMs;
  uint32_t pressStartMs;
  bool longHandled;
};

static ButtonState g_btnPrev = {BTN_PREV_PIN, HIGH, HIGH, 0, 0, false};
static ButtonState g_btnNext = {BTN_NEXT_PIN, HIGH, HIGH, 0, 0, false};
static ButtonState g_btnMode = {BTN_MODE_PIN, HIGH, HIGH, 0, 0, false};

// Detect whether an I2C pin pair has real external pull-ups connected (and is
// not floating or stuck LOW). On ESP32-C6 (ESP-IDF 5.1/5.3 legacy I2C driver),
// running an I2C transaction on an unpulled/empty bus can trigger
// i2c_hw_fsm_reset() -> i2c_master_clear_bus() which loops forever in
// i2c_ll_master_is_bus_clear_done().
//
// With internal ~45k pulldown enabled:
//   - External 2.2k..10k I2C pull-ups keep the line HIGH (>2.6V) -> returns true.
//   - An empty/floating pin (or LED load on GPIO6) pulls LOW     -> returns false.
static bool checkI2cPinsHavePullups(int sda, int scl, const char *label) {
  pinMode(sda, INPUT_PULLDOWN);
  pinMode(scl, INPUT_PULLDOWN);
  delay(2);
  int sdaPd = digitalRead(sda);
  int sclPd = digitalRead(scl);

  // Restore idle high-Z with pull-up
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delay(2);
  int sdaPu = digitalRead(sda);
  int sclPu = digitalRead(scl);

  SerialUSB.printf("[I2C] %s check: SDA%d(pd=%d,pu=%d) SCL%d(pd=%d,pu=%d)\n",
                   label, sda, sdaPd, sdaPu, scl, sclPd, sclPu);

  return (sdaPd == HIGH && sclPd == HIGH && sdaPu == HIGH && sclPu == HIGH);
}

static uint8_t probeKnownTargets(BusInfo &info) {
  static const uint8_t kTargets[4] = {
      OLED_ADDR_PRIMARY, OLED_ADDR_ALT, BNO08X_ADDR_PRIMARY, BNO08X_ADDR_ALT};
  info.foundCount = 0;
  for (uint8_t i = 0; i < 4; i++) {
    Wire.beginTransmission(kTargets[i]);
    if (Wire.endTransmission() == 0) {
      info.foundAddrs[info.foundCount++] = kTargets[i];
    }
  }
  return info.foundCount;
}

static uint8_t scanI2cBus(BusInfo &info) {
  info.foundCount = 0;
  uint8_t consecutiveTimeouts = 0;
  const uint16_t savedTimeout = Wire.getTimeOut();
  Wire.setTimeOut(20);

  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      consecutiveTimeouts = 0;
      if (info.foundCount < sizeof(info.foundAddrs)) {
        info.foundAddrs[info.foundCount++] = addr;
      }
    } else if (err == 5) {
      consecutiveTimeouts++;
      if (consecutiveTimeouts >= 2) {
        SerialUSB.printf("[I2C] Bus timeout on SDA%d/SCL%d\n",
                         info.sdaPin, info.sclPin);
        break;
      }
    } else {
      consecutiveTimeouts = 0;
    }
  }

  Wire.setTimeOut(savedTimeout);
  return info.foundCount;
}

static void printI2cScan(const BusInfo &info) {
  SerialUSB.printf("[I2C] Bus %s (SDA=GPIO%d, SCL=GPIO%d @ %lu Hz): ",
                   info.usingQwiic ? "QWIIC" : "HEADER",
                   info.sdaPin, info.sclPin,
                   static_cast<unsigned long>(I2C_CLOCK_HZ));
  if (info.foundCount == 0) {
    SerialUSB.println("no devices found.");
    return;
  }
  for (uint8_t i = 0; i < info.foundCount; i++) {
    SerialUSB.printf("0x%02X ", info.foundAddrs[i]);
  }
  SerialUSB.println();
}

static void initI2cBus() {
#if I2C_AUTO_PROBE
  bool qwiicOk = checkI2cPinsHavePullups(PULSAR_QWIIC_SDA, PULSAR_QWIIC_SCL, "QWIIC");
  bool headerOk = checkI2cPinsHavePullups(PULSAR_HEADER_SDA, PULSAR_HEADER_SCL, "HEADER");

  bool busStarted = false;
  uint8_t found = 0;

  // 1) Try QWIIC (GPIO 6/7) first if external pull-ups are present
  if (qwiicOk) {
    SerialUSB.println(F("[I2C] Probing QWIIC (SDA=GPIO6, SCL=GPIO7)..."));
    Wire.begin(PULSAR_QWIIC_SDA, PULSAR_QWIIC_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(50);
    busStarted = true;
    g_bus.sdaPin = PULSAR_QWIIC_SDA;
    g_bus.sclPin = PULSAR_QWIIC_SCL;
    g_bus.usingQwiic = true;
    found = probeKnownTargets(g_bus);
    printI2cScan(g_bus);
  }

  // 2) Try HEADER (GPIO 22/23) if QWIIC had no external pull-ups or no target devices
  if (found == 0 && headerOk) {
    if (busStarted) {
      Wire.end();
      busStarted = false;
      delay(20);
    }
    SerialUSB.println(F("[I2C] Probing HEADER (SDA=GPIO22/A4, SCL=GPIO23/A5)..."));
    Wire.begin(PULSAR_HEADER_SDA, PULSAR_HEADER_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(50);
    busStarted = true;
    g_bus.sdaPin = PULSAR_HEADER_SDA;
    g_bus.sclPin = PULSAR_HEADER_SCL;
    g_bus.usingQwiic = false;
    found = probeKnownTargets(g_bus);
    printI2cScan(g_bus);
  }

  g_i2cReady = busStarted;
  if (!busStarted) {
    g_bus.sdaPin = PULSAR_HEADER_SDA;
    g_bus.sclPin = PULSAR_HEADER_SCL;
    g_bus.usingQwiic = false;
    SerialUSB.println(F("[I2C] WARNING: No external I2C pull-ups detected on QWIIC (6/7) or HEADER (22/23)."));
    SerialUSB.println(F("[I2C] Connect BNO08x/SSD1306 (with 3.3V & GND) and retry automatically..."));
  }
#else
  if (checkI2cPinsHavePullups(I2C_MANUAL_SDA, I2C_MANUAL_SCL, "MANUAL")) {
    Wire.begin(I2C_MANUAL_SDA, I2C_MANUAL_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(50);
    g_i2cReady = true;
    g_bus.sdaPin = I2C_MANUAL_SDA;
    g_bus.sclPin = I2C_MANUAL_SCL;
    g_bus.usingQwiic = (I2C_MANUAL_SDA == PULSAR_QWIIC_SDA &&
                        I2C_MANUAL_SCL == PULSAR_QWIIC_SCL);
    probeKnownTargets(g_bus);
    printI2cScan(g_bus);
  } else {
    g_i2cReady = false;
    g_bus.sdaPin = I2C_MANUAL_SDA;
    g_bus.sclPin = I2C_MANUAL_SCL;
    SerialUSB.println(F("[I2C] WARNING: Manual I2C pins have no external pull-ups!"));
  }
#endif
}

static void setPage(OledPage page) {
  g_currentPage = page;
  g_lastPageSwitchMs = millis();
  SerialUSB.printf("[UI] Page %u/%u: %s (auto=%s)\n",
                   static_cast<unsigned>(page) + 1,
                   static_cast<unsigned>(OledPage::COUNT),
                   OledUi::pageName(page),
                   g_autoCycle ? "ON" : "OFF");
}

static void nextPage() {
  uint8_t next = (static_cast<uint8_t>(g_currentPage) + 1) %
                 static_cast<uint8_t>(OledPage::COUNT);
  setPage(static_cast<OledPage>(next));
}

static void prevPage() {
  uint8_t total = static_cast<uint8_t>(OledPage::COUNT);
  uint8_t prev = (static_cast<uint8_t>(g_currentPage) + total - 1) % total;
  setPage(static_cast<OledPage>(prev));
}

static ButtonEvent pollButton(ButtonState &btn, uint32_t now) {
  const bool raw = digitalRead(btn.pin);

  if (raw != btn.prevRaw) {
    btn.prevRaw = raw;
    btn.debounceMs = now;
  }

  if ((now - btn.debounceMs) >= BUTTON_DEBOUNCE_MS) {
    if (raw != btn.stable) {
      btn.stable = raw;
      if (btn.stable == LOW) {
        btn.pressStartMs = now;
        btn.longHandled = false;
      } else if (!btn.longHandled) {
        return ButtonEvent::ShortPress;
      }
    } else if (btn.stable == LOW && !btn.longHandled &&
               (now - btn.pressStartMs) >= BUTTON_LONG_PRESS_MS) {
      btn.longHandled = true;
      return ButtonEvent::LongPress;
    }
  }

  return ButtonEvent::None;
}

static void handleButtons() {
  const uint32_t now = millis();

  ButtonEvent evPrev = pollButton(g_btnPrev, now);
  if (evPrev == ButtonEvent::ShortPress) {
    SerialUSB.printf("[BTN] GPIO%u -> PREV\n", g_btnPrev.pin);
    g_autoCycle = false;
    prevPage();
  }

  ButtonEvent evNext = pollButton(g_btnNext, now);
  if (evNext == ButtonEvent::ShortPress) {
    SerialUSB.printf("[BTN] GPIO%u -> NEXT\n", g_btnNext.pin);
    g_autoCycle = false;
    nextPage();
  }

  ButtonEvent evMode = pollButton(g_btnMode, now);
  if (evMode == ButtonEvent::ShortPress) {
    if (g_currentPage == OledPage::LiveMotion) {
      g_autoCycle = !g_autoCycle;
      g_lastPageSwitchMs = now;
      SerialUSB.printf("[BTN] GPIO%u -> Auto-Cycle: %s\n",
                       g_btnMode.pin, g_autoCycle ? "ON" : "OFF");
    } else {
      SerialUSB.printf("[BTN] GPIO%u -> HOME (Live Motion)\n", g_btnMode.pin);
      g_autoCycle = false;
      setPage(OledPage::LiveMotion);
    }
  } else if (evMode == ButtonEvent::LongPress) {
    g_autoCycle = !g_autoCycle;
    g_lastPageSwitchMs = now;
    SerialUSB.printf("[BTN] GPIO%u HOLD -> Auto-Cycle: %s\n",
                     g_btnMode.pin, g_autoCycle ? "ON" : "OFF");
  }
}

static void printSerialHelp() {
  SerialUSB.println(F("\n=== UNIT Pulsar ESP32-C6 | BNO08x OLED Explorer ==="));
  SerialUSB.println(F("Commands:"));
  SerialUSB.println(F("  n / p   : Next / Previous OLED page"));
  SerialUSB.println(F("  1 .. 9  : Jump directly to page 1..9 (1 = Live 3D Motion)"));
  SerialUSB.println(F("  a       : Toggle Auto-Cycle mode (5s per page)"));
  SerialUSB.println(F("  l       : Toggle live 1Hz Serial telemetry"));
  SerialUSB.println(F("  s       : Run I2C bus scan"));
  SerialUSB.println(F("  r       : Re-initialize BNO08x IMU"));
  SerialUSB.println(F("  h       : Show this help"));
  SerialUSB.printf("Buttons (INPUT_PULLUP): GPIO%d=Prev | GPIO%d=Next | GPIO%d=Home/Auto\n\n",
                   BTN_PREV_PIN, BTN_NEXT_PIN, BTN_MODE_PIN);
}

static void handleSerial() {
  while (SerialUSB.available() > 0) {
    char c = static_cast<char>(SerialUSB.read());
    if (c == '\r' || c == '\n') continue;

    if (c >= '1' && c <= '9') {
      uint8_t idx = static_cast<uint8_t>(c - '1');
      if (idx < static_cast<uint8_t>(OledPage::COUNT)) {
        g_autoCycle = false;
        setPage(static_cast<OledPage>(idx));
      }
      continue;
    }

    switch (c) {
      case 'n':
      case 'N':
        g_autoCycle = false;
        nextPage();
        break;
      case 'p':
      case 'P':
        g_autoCycle = false;
        prevPage();
        break;
      case 'a':
      case 'A':
        g_autoCycle = !g_autoCycle;
        g_lastPageSwitchMs = millis();
        SerialUSB.printf("[UI] Auto-Cycle: %s\n", g_autoCycle ? "ON" : "OFF");
        break;
      case 'l':
      case 'L':
        g_liveSerialLog = !g_liveSerialLog;
        SerialUSB.printf("[LOG] Live telemetry: %s\n", g_liveSerialLog ? "ON" : "OFF");
        break;
      case 's':
      case 'S':
        if (g_i2cReady) {
          scanI2cBus(g_bus);
          printI2cScan(g_bus);
        } else {
          initI2cBus();
        }
        break;
      case 'r':
      case 'R':
        SerialUSB.println(F("[IMU] Re-initializing BNO08x..."));
        if (!g_i2cReady) initI2cBus();
        if (g_i2cReady) g_imu.begin(&Wire);
        break;
      case 'h':
      case 'H':
      case '?':
        printSerialHelp();
        break;
      default:
        break;
    }
  }
}

static void printPeriodicTelemetry() {
  if (!g_liveSerialLog || !SerialUSB) {
    return;
  }
  const ImuData &d = g_imu.data();
  if (!d.connected) {
    SerialUSB.printf("[STATUS] BNO08x not found on SDA%d/SCL%d (OLED:%s) | send 's' to scan\n",
                     g_bus.sdaPin, g_bus.sclPin,
                     g_oled.isReady() ? "OK" : "NO");
    return;
  }
  SerialUSB.printf("[IMU] Y:%+6.1f P:%+5.1f R:%+6.1f | LinAcc:%.2f | %s | Stp:%u | Page:%s\n",
                   d.yawDeg, d.pitchDeg, d.rollDeg,
                   d.linAccMag,
                   ImuManager::stabilityLabel(d.stabilityClass),
                   d.stepCount,
                   OledUi::pageName(g_currentPage));
}

static void updateStatusRgbLed() {
#if ENABLE_STATUS_RGB_LED
  const uint8_t b = RGB_LED_BRIGHTNESS;
  const uint32_t now = millis();
  const ImuData &d = g_imu.data();

  if (!d.connected) {
    bool blink = ((now / 400) % 2) == 0;
    rgbLedWrite(RGB_BUILTIN, blink ? b : 0, 0, 0);
    return;
  }

  // Flash magenta briefly on SHAKE / TAP event
  if (d.lastEventMs != 0 && (now - d.lastEventMs) < 350) {
    rgbLedWrite(RGB_BUILTIN, b * 2, 0, b * 2);
    return;
  }

  // Color reflects on-chip stability classifier
  switch (d.stabilityClass) {
    case STABILITY_CLASSIFIER_ON_TABLE:
    case STABILITY_CLASSIFIER_STATIONARY:
      rgbLedWrite(RGB_BUILTIN, 0, b, 0);        // Green: stationary
      break;
    case STABILITY_CLASSIFIER_STABLE:
      rgbLedWrite(RGB_BUILTIN, 0, b / 2, b);    // Cyan: stable in hand
      break;
    case STABILITY_CLASSIFIER_MOTION:
      rgbLedWrite(RGB_BUILTIN, b, b / 3, 0);    // Amber: active motion
      break;
    default:
      rgbLedWrite(RGB_BUILTIN, 0, 0, b);        // Blue: initializing
      break;
  }
#endif
}

void setup() {
  SerialUSB.begin(115200);
  // Wait briefly for USB Serial Monitor without blocking battery/headless boot
  uint32_t usbWaitStart = millis();
  while (!SerialUSB && (millis() - usbWaitStart) < 1200) {
    delay(10);
  }

  pinMode(BTN_PREV_PIN, INPUT_PULLUP);
  pinMode(BTN_NEXT_PIN, INPUT_PULLUP);
  pinMode(BTN_MODE_PIN, INPUT_PULLUP);
#if ENABLE_STATUS_RGB_LED
  rgbLedWrite(RGB_BUILTIN, 0, 0, RGB_LED_BRIGHTNESS);
#endif

  printSerialHelp();
  initI2cBus();

  if (g_i2cReady && g_oled.begin(&Wire, g_bus)) {
    SerialUSB.printf("[OLED] SSD1306 %dx%d ready at 0x%02X\n",
                     OLED_WIDTH, OLED_HEIGHT, g_bus.oledAddr);
    g_oled.showSplash(g_bus);
    delay(900);
  } else {
    SerialUSB.println(F("[OLED] SSD1306 not found at 0x3C/0x3D (continuing over SerialUSB)"));
  }

  if (g_i2cReady && g_imu.begin(&Wire)) {
    const ImuData &d = g_imu.data();
    SerialUSB.printf("[IMU] BNO08x ready at 0x%02X | Part %lu | FW %u.%u.%u\n",
                     d.i2cAddr,
                     static_cast<unsigned long>(d.swPartNumber),
                     d.fwMajor, d.fwMinor, d.fwPatch);
  } else {
    SerialUSB.println(F("[IMU] BNO08x not found at 0x4A/0x4B. Will retry automatically."));
  }

  g_lastPageSwitchMs = millis();
  g_lastImuRetryMs = millis();
  g_lastSerialLogMs = millis();
  g_lastOledUpdateMs = 0;
}

void loop() {
  const uint32_t now = millis();

  handleButtons();
  handleSerial();

  if (g_imu.isConnected()) {
    g_imu.poll();

    if (g_autoCycle && (now - g_lastPageSwitchMs) >= AUTO_CYCLE_INTERVAL_MS) {
      nextPage();
    }
  } else if ((now - g_lastImuRetryMs) >= IMU_RETRY_INTERVAL_MS) {
    g_lastImuRetryMs = now;
    if (!g_i2cReady) {
      initI2cBus();
      if (g_i2cReady && !g_oled.isReady()) {
        g_oled.begin(&Wire, g_bus);
      }
    }
    if (g_i2cReady) {
      probeKnownTargets(g_bus);
      if (g_imu.begin(&Wire)) {
        SerialUSB.printf("[IMU] BNO08x connected at 0x%02X!\n", g_imu.data().i2cAddr);
        g_lastPageSwitchMs = now;
      }
    }
  }

  if ((now - g_lastSerialLogMs) >= 1000) {
    g_lastSerialLogMs = now;
    printPeriodicTelemetry();
  }

  if ((now - g_lastOledUpdateMs) >= OLED_REFRESH_MS) {
    g_lastOledUpdateMs = now;
    uint32_t retryRemaining = 0;
    if (!g_imu.isConnected()) {
      uint32_t elapsed = now - g_lastImuRetryMs;
      retryRemaining = (elapsed < IMU_RETRY_INTERVAL_MS)
                           ? (IMU_RETRY_INTERVAL_MS - elapsed)
                           : 0;
    }
    g_oled.render(g_currentPage, g_imu.data(), g_bus, g_autoCycle, retryRemaining);
    updateStatusRgbLed();
  }
}
