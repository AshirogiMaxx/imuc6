#include "oled_ui.h"
#include <math.h>

// Lock SSD1306 I2C clock both during and after transfers so the shared bus
// remains at I2C_CLOCK_HZ for reliable BNO08x clock stretching.
OledUi::OledUi()
    : _display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN,
               I2C_CLOCK_HZ, I2C_CLOCK_HZ),
      _ready(false),
      _motionPeak(0.0f) {}

bool OledUi::begin(TwoWire *wire, BusInfo &busInfo) {
  (void)wire;
  _ready = false;

  const uint8_t addrs[2] = {OLED_ADDR_PRIMARY, OLED_ADDR_ALT};
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t addr = addrs[i];
    // Quick ACK check before calling SSD1306 begin
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      // periphBegin = false preserves our custom Wire.begin(SDA, SCL, freq) pins
      if (_display.begin(SSD1306_SWITCHCAPVCC, addr, true, false)) {
        _ready = true;
        busInfo.oledAddr = addr;
        _display.setTextWrap(false);
        _display.cp437(true);
        _display.clearDisplay();
        _display.display();
        return true;
      }
    }
  }

  return false;
}

void OledUi::showSplash(const BusInfo &busInfo) {
  if (!_ready) return;

  _display.clearDisplay();
  _display.drawRect(0, 0, OLED_WIDTH, OLED_HEIGHT, SSD1306_WHITE);

  _display.setTextSize(1);
  _display.setTextColor(SSD1306_WHITE);
  _display.setCursor(10, 8);
  _display.print(F("UNIT PULSAR ESP32C6"));

  _display.drawFastHLine(6, 19, OLED_WIDTH - 12, SSD1306_WHITE);

  _display.setCursor(14, 25);
  _display.print(F("BNO08x IMU Explorer"));

#if OLED_HEIGHT >= 64
  _display.setCursor(10, 38);
  _display.printf("I2C:%s SDA%d/SCL%d",
                  busInfo.usingQwiic ? "QWIIC" : "HDR",
                  busInfo.sdaPin, busInfo.sclPin);

  _display.setCursor(16, 50);
  _display.print(F("Initializing IMU..."));
#endif

  _display.display();
}

const char *OledUi::pageName(OledPage page) {
  switch (page) {
    case OledPage::LiveMotion:  return "LIVE MOTION";
    case OledPage::Overview:    return "BNO08x 9-DOF";
    case OledPage::Orientation: return "ORIENTATION";
    case OledPage::Quaternion:  return "QUATERNION";
    case OledPage::LinearAccel: return "LINEAR ACCEL";
    case OledPage::Gravity:     return "GRAVITY VEC";
    case OledPage::Gyroscope:   return "GYROSCOPE";
    case OledPage::Compass:     return "COMPASS MAG";
    case OledPage::SmartHub:    return "SMART HUB";
    default:                    return "IMU";
  }
}

void OledUi::drawHeader(uint8_t pageNum, uint8_t totalPages, const char *title, bool autoCycle) {
  _display.fillRect(0, 0, OLED_WIDTH, 10, SSD1306_WHITE);
  _display.setTextSize(1);
  _display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  _display.setCursor(2, 1);
  _display.print(title);

  // Right-aligned page indicator (e.g. "A 2/8" or "2/8")
  char badge[10];
  if (autoCycle) {
    snprintf(badge, sizeof(badge), "A %u/%u", pageNum, totalPages);
  } else {
    snprintf(badge, sizeof(badge), "%u/%u", pageNum, totalPages);
  }
  int16_t badgeW = static_cast<int16_t>(strlen(badge) * 6);
  _display.setCursor(OLED_WIDTH - badgeW - 2, 1);
  _display.print(badge);

  _display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
}

void OledUi::drawDescription(const char *desc) {
  _display.setTextSize(1);
  _display.setTextColor(SSD1306_WHITE);
  _display.setCursor(0, 12);
  _display.print(desc);
  _display.drawFastHLine(0, 21, OLED_WIDTH, SSD1306_WHITE);
}

void OledUi::drawCenteredBar(int16_t x, int16_t y, int16_t w, int16_t h,
                             float value, float maxAbs) {
  _display.drawRect(x, y, w, h, SSD1306_WHITE);
  int16_t mid = x + w / 2;
  _display.drawFastVLine(mid, y, h, SSD1306_WHITE);

  if (maxAbs <= 0.0f) return;
  float norm = value / maxAbs;
  if (norm > 1.0f) norm = 1.0f;
  if (norm < -1.0f) norm = -1.0f;

  int16_t halfW = (w / 2) - 2;
  int16_t barLen = static_cast<int16_t>(fabsf(norm) * halfW);
  if (barLen < 1) return;

  if (norm >= 0.0f) {
    _display.fillRect(mid + 1, y + 1, barLen, h - 2, SSD1306_WHITE);
  } else {
    _display.fillRect(mid - barLen, y + 1, barLen, h - 2, SSD1306_WHITE);
  }
}

void OledUi::drawAccuracyBars(int16_t x, int16_t y, uint8_t level) {
  level &= 0x03;
  for (uint8_t i = 0; i < 3; i++) {
    int16_t bh = 3 + i * 2;
    int16_t bx = x + i * 4;
    int16_t by = y + (7 - bh);
    if (level > i) {
      _display.fillRect(bx, by, 3, bh, SSD1306_WHITE);
    } else {
      _display.drawRect(bx, by, 3, bh, SSD1306_WHITE);
    }
  }
}

void OledUi::render(OledPage page, const ImuData &imu, const BusInfo &busInfo,
                    bool autoCycle, uint32_t nextRetryMs) {
  if (!_ready) return;

  _display.clearDisplay();

  if (!imu.connected) {
    renderNoImu(busInfo, nextRetryMs);
    _display.display();
    return;
  }

  const uint8_t pageNum = static_cast<uint8_t>(page) + 1;
  const uint8_t totalPages = static_cast<uint8_t>(OledPage::COUNT);
  drawHeader(pageNum, totalPages, pageName(page), autoCycle);

  switch (page) {
    case OledPage::LiveMotion:  renderLiveMotion(imu);        break;
    case OledPage::Overview:    renderOverview(imu, busInfo); break;
    case OledPage::Orientation: renderOrientation(imu);       break;
    case OledPage::Quaternion:  renderQuaternion(imu);        break;
    case OledPage::LinearAccel: renderLinearAccel(imu);       break;
    case OledPage::Gravity:     renderGravity(imu);           break;
    case OledPage::Gyroscope:   renderGyroscope(imu);         break;
    case OledPage::Compass:     renderCompass(imu);           break;
    case OledPage::SmartHub:    renderSmartHub(imu);          break;
    default:                    renderLiveMotion(imu);        break;
  }

  _display.display();
}

void OledUi::renderNoImu(const BusInfo &busInfo, uint32_t nextRetryMs) {
  drawHeader(0, 0, "BNO08x NOT FOUND", false);

  _display.setTextSize(1);
  _display.setCursor(0, 13);
  _display.printf("Bus:%s SDA%d SCL%d",
                  busInfo.usingQwiic ? "QWIIC" : "HDR",
                  busInfo.sdaPin, busInfo.sclPin);

#if OLED_HEIGHT >= 64
  _display.setCursor(0, 24);
  _display.print(F("Check 3V3/GND/SDA/SCL"));

  _display.setCursor(0, 35);
  _display.print(F("I2C:"));
  if (busInfo.foundCount == 0) {
    _display.print(F(" none"));
  } else {
    for (uint8_t i = 0; i < busInfo.foundCount && i < 4; i++) {
      _display.printf(" %02X", busInfo.foundAddrs[i]);
    }
  }

  _display.setCursor(0, 46);
  _display.print(F("Expect BNO08x:4A/4B"));

  _display.setCursor(0, 56);
  uint32_t sec = (nextRetryMs + 999) / 1000;
  _display.printf("Retrying in %lus...", static_cast<unsigned long>(sec));
#endif
}

void OledUi::renderLiveMotion(const ImuData &imu) {
  // Build 3x3 rotation matrix from unit quaternion (w, x, y, z)
  float w = imu.quatR;
  float x = imu.quatI;
  float y = imu.quatJ;
  float z = imu.quatK;
  const float qNorm = sqrtf(w * w + x * x + y * y + z * z);
  if (qNorm > 1e-6f) {
    w /= qNorm;
    x /= qNorm;
    y /= qNorm;
    z /= qNorm;
  } else {
    w = 1.0f;
    x = y = z = 0.0f;
  }

  const float r00 = 1.0f - 2.0f * (y * y + z * z);
  const float r01 = 2.0f * (x * y - w * z);
  const float r02 = 2.0f * (x * z + w * y);
  const float r10 = 2.0f * (x * y + w * z);
  const float r11 = 1.0f - 2.0f * (x * x + z * z);
  const float r12 = 2.0f * (y * z - w * x);
  const float r20 = 2.0f * (x * z - w * y);
  const float r21 = 2.0f * (y * z + w * x);
  const float r22 = 1.0f - 2.0f * (x * x + y * y);

  // 3D IMU board slab (8 corners) + front heading arrow tip + top +Z marker
  static const float kVerts[10][3] = {
      {-0.82f, -0.58f, -0.18f}, // 0: bottom-back-left
      { 0.82f, -0.58f, -0.18f}, // 1: bottom-back-right
      { 0.82f,  0.58f, -0.18f}, // 2: bottom-front-right
      {-0.82f,  0.58f, -0.18f}, // 3: bottom-front-left
      {-0.82f, -0.58f,  0.18f}, // 4: top-back-left
      { 0.82f, -0.58f,  0.18f}, // 5: top-back-right
      { 0.82f,  0.58f,  0.18f}, // 6: top-front-right
      {-0.82f,  0.58f,  0.18f}, // 7: top-front-left
      { 0.00f,  1.02f,  0.00f}, // 8: front (+Y) nose pointer
      { 0.00f,  0.00f,  0.52f}, // 9: top (+Z) normal indicator
  };

  static const uint8_t kEdges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0}, // bottom face
      {4, 5}, {5, 6}, {6, 7}, {7, 4}, // top face
      {0, 4}, {1, 5}, {2, 6}, {3, 7}, // vertical edges
  };

  // Slight downward camera angle (~28 deg) so flat board shows clear 3D depth
  const float cosCam = 0.883f;
  const float sinCam = 0.469f;
#if OLED_HEIGHT >= 64
  const int16_t cx = 32;
  const int16_t cy = 37;
  const float scale = 54.0f;
#else
  const int16_t cx = 20;
  const int16_t cy = 21;
  const float scale = 22.0f;
#endif
  const float camDist = 3.6f;

  int16_t px[10];
  int16_t py[10];
  for (uint8_t i = 0; i < 10; i++) {
    const float vx = kVerts[i][0];
    const float vy = kVerts[i][1];
    const float vz = kVerts[i][2];

    const float wx = r00 * vx + r01 * vy + r02 * vz;
    const float wy = r10 * vx + r11 * vy + r12 * vz;
    const float wz = r20 * vx + r21 * vy + r22 * vz;

    const float depth = wy * cosCam - wz * sinCam;
    const float sy = wz * cosCam + wy * sinCam;
    float denom = camDist - depth;
    if (denom < 0.8f) denom = 0.8f;

    px[i] = cx + static_cast<int16_t>((wx * scale) / denom);
    py[i] = cy - static_cast<int16_t>((sy * scale) / denom);
  }

  // Draw 3D wireframe IMU board
  for (uint8_t e = 0; e < 12; e++) {
    _display.drawLine(px[kEdges[e][0]], py[kEdges[e][0]],
                      px[kEdges[e][1]], py[kEdges[e][1]], SSD1306_WHITE);
  }

  // Draw front nose indicator arrow (front edge center -> nose tip + dot)
  int16_t frontMidX = (px[2] + px[3] + px[6] + px[7]) / 4;
  int16_t frontMidY = (py[2] + py[3] + py[6] + py[7]) / 4;
  _display.drawLine(frontMidX, frontMidY, px[8], py[8], SSD1306_WHITE);
  _display.fillCircle(px[8], py[8], 2, SSD1306_WHITE);

  // Draw top-surface (+Z) pin so upright vs upside-down is obvious
  int16_t topMidX = (px[4] + px[5] + px[6] + px[7]) / 4;
  int16_t topMidY = (py[4] + py[5] + py[6] + py[7]) / 4;
  _display.drawLine(topMidX, topMidY, px[9], py[9], SSD1306_WHITE);
  _display.drawPixel(px[9], py[9], SSD1306_WHITE);

  // Compute live motion energy combining linear acceleration + angular spin
  const float gyroMag = sqrtf(imu.gyroX * imu.gyroX +
                              imu.gyroY * imu.gyroY +
                              imu.gyroZ * imu.gyroZ);
  float energy = (imu.linAccMag / 8.0f) + (gyroMag / 180.0f);
  if (energy > 1.0f) energy = 1.0f;
  if (energy > _motionPeak) {
    _motionPeak = energy;
  } else {
    _motionPeak *= 0.90f; // Smooth peak-hold decay
    if (_motionPeak < 0.01f) _motionPeak = 0.0f;
  }

  // Classify immediate real-time movement state
  const bool eventActive = (imu.lastEventMs != 0) &&
                           ((millis() - imu.lastEventMs) < 1200);
  const char *motionLabel = "LEVEL";
  bool highlightState = false;
  if (eventActive) {
    motionLabel = imu.lastEventText;
    highlightState = true;
  } else if (gyroMag > 35.0f) {
    motionLabel = "SPINNING";
    highlightState = true;
  } else if (imu.linAccMag > 0.75f) {
    motionLabel = "MOVING";
    highlightState = true;
  } else if (fabsf(imu.pitchDeg) > 20.0f || fabsf(imu.rollDeg) > 20.0f) {
    motionLabel = "TILTED";
  }

#if OLED_HEIGHT >= 64
  // Right panel: live motion state, Euler angles, and motion energy meter
  _display.drawFastVLine(66, 11, OLED_HEIGHT - 11, SSD1306_WHITE);

  if (highlightState) {
    _display.fillRect(68, 12, 59, 9, SSD1306_WHITE);
    _display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    _display.setCursor(70, 13);
    _display.printf("%.9s", motionLabel);
    _display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
  } else {
    _display.setCursor(70, 13);
    _display.printf("%-9.9s", motionLabel);
  }

  _display.setCursor(69, 24);
  _display.printf("YAW:%+4.0f", imu.yawDeg);
  _display.setCursor(69, 33);
  _display.printf("PIT:%+4.0f", imu.pitchDeg);
  _display.setCursor(69, 42);
  _display.printf("ROL:%+4.0f", imu.rollDeg);

  // Motion energy bar with peak-hold tick
  _display.setCursor(69, 53);
  _display.print('M');
  const int16_t bx = 77;
  const int16_t by = 53;
  const int16_t bw = 49;
  const int16_t bh = 8;
  _display.drawRect(bx, by, bw, bh, SSD1306_WHITE);
  int16_t fillW = static_cast<int16_t>(energy * (bw - 2));
  if (fillW > 0) {
    _display.fillRect(bx + 1, by + 1, fillW, bh - 2, SSD1306_WHITE);
  }
  int16_t peakX = bx + 1 + static_cast<int16_t>(_motionPeak * (bw - 3));
  if (_motionPeak > 0.05f) {
    _display.drawFastVLine(peakX, by + 1, bh - 2, SSD1306_WHITE);
  }
#else
  _display.setCursor(44, 12);
  _display.printf("%.10s", motionLabel);
  _display.setCursor(44, 22);
  _display.printf("P%+3.0f R%+3.0f", imu.pitchDeg, imu.rollDeg);
#endif
}

void OledUi::renderOverview(const ImuData &imu, const BusInfo &busInfo) {
  drawDescription("On-chip 9-DOF IMU Hub");

#if OLED_HEIGHT >= 64
  _display.setCursor(0, 24);
  _display.print(F("ARM M0 fuses Acc+Gyr+"));
  _display.setCursor(0, 33);
  _display.print(F("Mag -> Quat/AI/Steps"));

  _display.setCursor(0, 44);
  _display.printf("I2C:0x%02X FW:%u.%u.%u",
                  imu.i2cAddr, imu.fwMajor, imu.fwMinor, imu.fwPatch);

  _display.setCursor(0, 55);
  _display.printf("%s %.0fHz BTN:Next",
                  busInfo.usingQwiic ? "QWIIC" : "HDR",
                  imu.eventsPerSec);
#else
  _display.setCursor(0, 23);
  _display.printf("0x%02X FW%u.%u %.0fHz",
                  imu.i2cAddr, imu.fwMajor, imu.fwMinor, imu.eventsPerSec);
#endif
}

void OledUi::renderOrientation(const ImuData &imu) {
  drawDescription("9-DOF Fused Tilt/Hdg");

  // Numeric Euler angles on the left
  _display.setCursor(0, 24);
  _display.printf("Yaw:%+6.1f", imu.yawDeg);

#if OLED_HEIGHT >= 64
  _display.setCursor(0, 34);
  _display.printf("Pit:%+6.1f", imu.pitchDeg);

  _display.setCursor(0, 44);
  _display.printf("Rol:%+6.1f", imu.rollDeg);

  _display.setCursor(0, 55);
  _display.printf("Acc:%-5s", ImuManager::accuracyLabel(imu.rotAccuracyLevel));
  drawAccuracyBars(62, 55, imu.rotAccuracyLevel);

  // Live 2D bubble-level / tilt horizon on the right
  const int16_t cx = 104;
  const int16_t cy = 43;
  const int16_t radius = 18;
  _display.drawCircle(cx, cy, radius, SSD1306_WHITE);
  _display.drawFastHLine(cx - radius, cy, radius * 2 + 1, SSD1306_WHITE);
  _display.drawFastVLine(cx, cy - radius, radius * 2 + 1, SSD1306_WHITE);

  // Map roll/pitch (-60..+60 deg) inside the circle
  float nx = constrain(imu.rollDeg / 60.0f, -1.0f, 1.0f);
  float ny = constrain(imu.pitchDeg / 60.0f, -1.0f, 1.0f);
  float dist = sqrtf(nx * nx + ny * ny);
  if (dist > 1.0f) {
    nx /= dist;
    ny /= dist;
  }
  int16_t bx = cx + static_cast<int16_t>(nx * (radius - 4));
  int16_t by = cy + static_cast<int16_t>(ny * (radius - 4));
  _display.fillCircle(bx, by, 3, SSD1306_WHITE);
#endif
}

void OledUi::renderQuaternion(const ImuData &imu) {
  drawDescription("Gimbal-lock-free 3D");

  _display.setCursor(0, 24);
  _display.printf("W(r):%+6.3f  X:%+6.3f", imu.quatR, imu.quatI);

#if OLED_HEIGHT >= 64
  _display.setCursor(0, 35);
  _display.printf("Y(j):%+6.3f  Z:%+6.3f", imu.quatJ, imu.quatK);

  _display.drawFastHLine(0, 46, OLED_WIDTH, SSD1306_WHITE);

  _display.setCursor(0, 50);
  _display.printf("Err:+/-%4.1f deg", imu.rotAccuracyDeg);
  drawAccuracyBars(114, 50, imu.rotAccuracyLevel);
#endif
}

void OledUi::renderLinearAccel(const ImuData &imu) {
  drawDescription("Motion minus Gravity");

#if OLED_HEIGHT >= 64
  const float maxG = 12.0f; // +/- 12 m/s^2 full scale

  _display.setCursor(0, 24);
  _display.printf("X:%+5.2f", imu.linAccX);
  drawCenteredBar(50, 24, 76, 7, imu.linAccX, maxG);

  _display.setCursor(0, 34);
  _display.printf("Y:%+5.2f", imu.linAccY);
  drawCenteredBar(50, 34, 76, 7, imu.linAccY, maxG);

  _display.setCursor(0, 44);
  _display.printf("Z:%+5.2f", imu.linAccZ);
  drawCenteredBar(50, 44, 76, 7, imu.linAccZ, maxG);

  _display.setCursor(0, 55);
  _display.printf("|a|:%4.2f m/s2 (0=st)", imu.linAccMag);
#else
  _display.setCursor(0, 23);
  _display.printf("X%+4.1f Y%+4.1f Z%+4.1f", imu.linAccX, imu.linAccY, imu.linAccZ);
#endif
}

void OledUi::renderGravity(const ImuData &imu) {
  drawDescription("Isolated Earth 1g vec");

#if OLED_HEIGHT >= 64
  const float maxG = 10.5f;

  _display.setCursor(0, 24);
  _display.printf("X:%+5.2f", imu.gravX);
  drawCenteredBar(50, 24, 76, 7, imu.gravX, maxG);

  _display.setCursor(0, 34);
  _display.printf("Y:%+5.2f", imu.gravY);
  drawCenteredBar(50, 34, 76, 7, imu.gravY, maxG);

  _display.setCursor(0, 44);
  _display.printf("Z:%+5.2f", imu.gravZ);
  drawCenteredBar(50, 44, 76, 7, imu.gravZ, maxG);

  _display.setCursor(0, 55);
  _display.printf("%4.2fg %s",
                  imu.gravMag / 9.80665f,
                  ImuManager::dominantFaceLabel(imu.gravX, imu.gravY, imu.gravZ));
#else
  _display.setCursor(0, 23);
  _display.printf("g=%.2f %s", imu.gravMag,
                  ImuManager::dominantFaceLabel(imu.gravX, imu.gravY, imu.gravZ));
#endif
}

void OledUi::renderGyroscope(const ImuData &imu) {
  drawDescription("Calib spin rate deg/s");

#if OLED_HEIGHT >= 64
  const float maxDps = 250.0f;

  _display.setCursor(0, 24);
  _display.printf("X:%+6.1f", imu.gyroX);
  drawCenteredBar(56, 24, 70, 7, imu.gyroX, maxDps);

  _display.setCursor(0, 34);
  _display.printf("Y:%+6.1f", imu.gyroY);
  drawCenteredBar(56, 34, 70, 7, imu.gyroY, maxDps);

  _display.setCursor(0, 44);
  _display.printf("Z:%+6.1f", imu.gyroZ);
  drawCenteredBar(56, 44, 70, 7, imu.gyroZ, maxDps);

  _display.setCursor(0, 55);
  _display.printf("Bias Calib: %-5s", ImuManager::accuracyLabel(imu.gyroAccuracyLevel));
  drawAccuracyBars(114, 55, imu.gyroAccuracyLevel);
#else
  _display.setCursor(0, 23);
  _display.printf("X%+4.0f Y%+4.0f Z%+4.0f", imu.gyroX, imu.gyroY, imu.gyroZ);
#endif
}

void OledUi::renderCompass(const ImuData &imu) {
  drawDescription("3D Mag + North Headng");

  _display.setCursor(0, 24);
  _display.printf("X:%+5.1f uT", imu.magX);

#if OLED_HEIGHT >= 64
  _display.setCursor(0, 34);
  _display.printf("Y:%+5.1f uT", imu.magY);

  _display.setCursor(0, 44);
  _display.printf("Z:%+5.1f uT", imu.magZ);

  _display.setCursor(0, 55);
  _display.printf("Hdg:%3.0f %-2s", imu.compassHeadingDeg,
                  ImuManager::cardinalLabel(imu.compassHeadingDeg));
  drawAccuracyBars(66, 55, imu.magAccuracyLevel);

  // Rotating Compass Rose on the right
  const int16_t cx = 104;
  const int16_t cy = 43;
  const int16_t r = 18;
  _display.drawCircle(cx, cy, r, SSD1306_WHITE);
  // Subtle cardinal ticks
  _display.drawPixel(cx, cy - r + 2, SSD1306_WHITE);
  _display.drawPixel(cx, cy + r - 2, SSD1306_WHITE);
  _display.drawPixel(cx - r + 2, cy, SSD1306_WHITE);
  _display.drawPixel(cx + r - 2, cy, SSD1306_WHITE);

  // Needle points toward magnetic North relative to board heading
  float rad = (-imu.compassHeadingDeg) * DEG_TO_RAD;
  int16_t tipX = cx + static_cast<int16_t>(sinf(rad) * (r - 4));
  int16_t tipY = cy - static_cast<int16_t>(cosf(rad) * (r - 4));
  int16_t tailX = cx - static_cast<int16_t>(sinf(rad) * (r - 9));
  int16_t tailY = cy + static_cast<int16_t>(cosf(rad) * (r - 9));

  _display.drawLine(tailX, tailY, tipX, tipY, SSD1306_WHITE);
  _display.fillCircle(tipX, tipY, 2, SSD1306_WHITE);
  _display.drawPixel(cx, cy, SSD1306_WHITE);
#endif
}

void OledUi::renderSmartHub(const ImuData &imu) {
  drawDescription("On-chip AI Motion Hub");

#if OLED_HEIGHT >= 64
  _display.setCursor(0, 24);
  _display.printf("State: %s", ImuManager::stabilityLabel(imu.stabilityClass));

  _display.setCursor(0, 34);
  _display.printf("Act:%-9s %3u%%",
                  ImuManager::activityLabel(imu.activityState),
                  imu.activityConfidence);

  _display.setCursor(0, 44);
  _display.printf("Steps: %u", imu.stepCount);

  bool eventActive = (imu.lastEventMs != 0) &&
                     ((millis() - imu.lastEventMs) < EVENT_HIGHLIGHT_MS);
  if (eventActive) {
    _display.fillRect(0, 54, OLED_WIDTH, 10, SSD1306_WHITE);
    _display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    _display.setCursor(4, 55);
    _display.printf("EVENT: %s", imu.lastEventText);
    _display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
  } else {
    _display.setCursor(0, 55);
    _display.print(F("Try: Shake/Tap/Walk!"));
  }
#else
  _display.setCursor(0, 23);
  _display.printf("%s Stp:%u",
                  ImuManager::stabilityLabel(imu.stabilityClass),
                  imu.stepCount);
#endif
}
