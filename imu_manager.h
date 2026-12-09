#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include "config.h"

struct ImuData {
  // Connection & firmware info
  bool connected = false;
  uint8_t i2cAddr = 0;
  uint8_t fwMajor = 0;
  uint8_t fwMinor = 0;
  uint16_t fwPatch = 0;
  uint32_t swPartNumber = 0;
  uint32_t resetCount = 0;
  uint32_t totalEvents = 0;
  float eventsPerSec = 0.0f;

  // 9-DOF Rotation Vector (Quaternion + derived Euler)
  float quatR = 1.0f;
  float quatI = 0.0f;
  float quatJ = 0.0f;
  float quatK = 0.0f;
  float rotAccuracyDeg = 0.0f;
  uint8_t rotAccuracyLevel = 0; // 0=Unrel, 1=Low, 2=Med, 3=High
  float yawDeg = 0.0f;          // -180..+180
  float pitchDeg = 0.0f;        // -90..+90
  float rollDeg = 0.0f;         // -180..+180
  bool hasRotation = false;

  // Linear Acceleration (m/s^2, gravity removed)
  float linAccX = 0.0f;
  float linAccY = 0.0f;
  float linAccZ = 0.0f;
  float linAccMag = 0.0f;

  // Gravity Vector (m/s^2, ~9.81 m/s^2)
  float gravX = 0.0f;
  float gravY = 0.0f;
  float gravZ = 9.81f;
  float gravMag = 9.81f;

  // Calibrated Gyroscope (deg/s)
  float gyroX = 0.0f;
  float gyroY = 0.0f;
  float gyroZ = 0.0f;
  uint8_t gyroAccuracyLevel = 0;

  // Calibrated Magnetometer (uT) + Compass Heading
  float magX = 0.0f;
  float magY = 0.0f;
  float magZ = 0.0f;
  float compassHeadingDeg = 0.0f; // 0..360 (0=N, 90=E, 180=S, 270=W)
  uint8_t magAccuracyLevel = 0;

  // On-Chip Smart Motion & Activity Classifiers
  uint16_t stepCount = 0;
  uint8_t stabilityClass = STABILITY_CLASSIFIER_UNKNOWN;
  uint8_t activityState = PAC_UNKNOWN;
  uint8_t activityConfidence = 0;

  // Transient Gesture Events (Shake / Tap)
  char lastEventText[20] = "None";
  uint32_t lastEventMs = 0;
};

class ImuManager {
public:
  ImuManager();

  bool begin(TwoWire *wire = &Wire);
  void poll();

  const ImuData &data() const { return _data; }
  bool isConnected() const { return _data.connected; }

  // Human-readable helpers for OLED & Serial
  static const char *accuracyLabel(uint8_t level);
  static const char *stabilityLabel(uint8_t classification);
  static const char *activityLabel(uint8_t pacState);
  static const char *cardinalLabel(float headingDeg);
  static const char *dominantFaceLabel(float gx, float gy, float gz);

private:
  bool enableAllReports();
  void processEvent(const sh2_SensorValue_t &ev);
  void updateEulerFromQuaternion(float qr, float qi, float qj, float qk);
  void updateEventRate();

  Adafruit_BNO08x _bno;
  TwoWire *_wire;
  ImuData _data;

  uint32_t _rateWindowStartMs;
  uint32_t _rateWindowEvents;
};
