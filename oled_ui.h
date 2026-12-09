#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "imu_manager.h"

enum class OledPage : uint8_t {
  LiveMotion = 0,
  Overview,
  Orientation,
  Quaternion,
  LinearAccel,
  Gravity,
  Gyroscope,
  Compass,
  SmartHub,
  COUNT
};

struct BusInfo {
  int sdaPin = -1;
  int sclPin = -1;
  bool usingQwiic = true;
  uint8_t oledAddr = 0;
  uint8_t foundAddrs[8] = {0};
  uint8_t foundCount = 0;
};

class OledUi {
public:
  OledUi();

  bool begin(TwoWire *wire, BusInfo &busInfo);
  bool isReady() const { return _ready; }

  void showSplash(const BusInfo &busInfo);
  void render(OledPage page, const ImuData &imu, const BusInfo &busInfo,
              bool autoCycle, uint32_t nextRetryMs);

  static const char *pageName(OledPage page);

private:
  void drawHeader(uint8_t pageNum, uint8_t totalPages, const char *title, bool autoCycle);
  void drawDescription(const char *desc);
  void drawCenteredBar(int16_t x, int16_t y, int16_t w, int16_t h, float value, float maxAbs);
  void drawAccuracyBars(int16_t x, int16_t y, uint8_t level);

  void renderNoImu(const BusInfo &busInfo, uint32_t nextRetryMs);
  void renderLiveMotion(const ImuData &imu);
  void renderOverview(const ImuData &imu, const BusInfo &busInfo);
  void renderOrientation(const ImuData &imu);
  void renderQuaternion(const ImuData &imu);
  void renderLinearAccel(const ImuData &imu);
  void renderGravity(const ImuData &imu);
  void renderGyroscope(const ImuData &imu);
  void renderCompass(const ImuData &imu);
  void renderSmartHub(const ImuData &imu);

  Adafruit_SSD1306 _display;
  bool _ready;
  float _motionPeak;
};
