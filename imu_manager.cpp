#include "imu_manager.h"
#include <math.h>

ImuManager::ImuManager()
    : _bno(BNO08X_RESET_PIN),
      _wire(&Wire),
      _rateWindowStartMs(0),
      _rateWindowEvents(0) {}

bool ImuManager::begin(TwoWire *wire) {
  _wire = wire;
  _data.connected = false;

  const uint8_t candidates[2] = {BNO08X_ADDR_PRIMARY, BNO08X_ADDR_ALT};
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t addr = candidates[i];
    if (_bno.begin_I2C(addr, _wire)) {
      _data.connected = true;
      _data.i2cAddr = addr;
      break;
    }
    delay(20);
  }

  if (!_data.connected) {
    return false;
  }

  // Record SH-2 firmware metadata from the sensor hub
  if (_bno.prodIds.numEntries > 0) {
    const sh2_ProductId_t &p = _bno.prodIds.entry[0];
    _data.swPartNumber = p.swPartNumber;
    _data.fwMajor = p.swVersionMajor;
    _data.fwMinor = p.swVersionMinor;
    _data.fwPatch = p.swVersionPatch;
  }

  _rateWindowStartMs = millis();
  _rateWindowEvents = 0;

  enableAllReports();
  return true;
}

bool ImuManager::enableAllReports() {
  bool ok = true;

  // Core 9-DOF fusion output (Quaternion + Accuracy)
  ok &= _bno.enableReport(SH2_ROTATION_VECTOR, REPORT_US_ROTATION);

  // Gravity-separated linear acceleration and gravity vector
  ok &= _bno.enableReport(SH2_LINEAR_ACCELERATION, REPORT_US_LINEAR_ACCEL);
  ok &= _bno.enableReport(SH2_GRAVITY, REPORT_US_GRAVITY);

  // Calibrated gyroscope and magnetometer
  ok &= _bno.enableReport(SH2_GYROSCOPE_CALIBRATED, REPORT_US_GYRO);
  ok &= _bno.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, REPORT_US_MAG);

  // Hardware classifiers & gesture engines (best-effort; some variants vary)
  _bno.enableReport(SH2_STEP_COUNTER, REPORT_US_STEPS);
  _bno.enableReport(SH2_STABILITY_CLASSIFIER, REPORT_US_STABILITY);
  _bno.enableReport(SH2_PERSONAL_ACTIVITY_CLASSIFIER, REPORT_US_ACTIVITY);
  _bno.enableReport(SH2_SHAKE_DETECTOR, REPORT_US_SHAKE);
  _bno.enableReport(SH2_TAP_DETECTOR, REPORT_US_TAP);

  return ok;
}

void ImuManager::poll() {
  if (!_data.connected) {
    return;
  }

  // Recover automatically if BNO08x experiences a brownout or I2C soft reset
  if (_bno.wasReset()) {
    _data.resetCount++;
    SerialUSB.printf("[IMU] BNO08x reset detected (#%lu), re-enabling reports...\n",
                     static_cast<unsigned long>(_data.resetCount));
    enableAllReports();
  }

  // Drain pending SHTP packets without starving the OLED or button loop
  sh2_SensorValue_t ev;
  for (uint8_t n = 0; n < 8; n++) {
    if (!_bno.getSensorEvent(&ev)) {
      break;
    }
    processEvent(ev);
    _data.totalEvents++;
    _rateWindowEvents++;
  }

  updateEventRate();
}

void ImuManager::processEvent(const sh2_SensorValue_t &ev) {
  const uint8_t accLevel = ev.status & 0x03;

  switch (ev.sensorId) {
    case SH2_ROTATION_VECTOR: {
      const auto &rv = ev.un.rotationVector;
      _data.quatR = rv.real;
      _data.quatI = rv.i;
      _data.quatJ = rv.j;
      _data.quatK = rv.k;
      _data.rotAccuracyDeg = rv.accuracy * RAD_TO_DEG;
      _data.rotAccuracyLevel = accLevel;
      _data.hasRotation = true;
      updateEulerFromQuaternion(rv.real, rv.i, rv.j, rv.k);
      break;
    }

    case SH2_LINEAR_ACCELERATION: {
      const auto &la = ev.un.linearAcceleration;
      _data.linAccX = la.x;
      _data.linAccY = la.y;
      _data.linAccZ = la.z;
      _data.linAccMag = sqrtf(la.x * la.x + la.y * la.y + la.z * la.z);
      break;
    }

    case SH2_GRAVITY: {
      const auto &g = ev.un.gravity;
      _data.gravX = g.x;
      _data.gravY = g.y;
      _data.gravZ = g.z;
      _data.gravMag = sqrtf(g.x * g.x + g.y * g.y + g.z * g.z);
      break;
    }

    case SH2_GYROSCOPE_CALIBRATED: {
      const auto &gy = ev.un.gyroscope;
      _data.gyroX = gy.x * RAD_TO_DEG;
      _data.gyroY = gy.y * RAD_TO_DEG;
      _data.gyroZ = gy.z * RAD_TO_DEG;
      _data.gyroAccuracyLevel = accLevel;
      break;
    }

    case SH2_MAGNETIC_FIELD_CALIBRATED: {
      const auto &m = ev.un.magneticField;
      _data.magX = m.x;
      _data.magY = m.y;
      _data.magZ = m.z;
      _data.magAccuracyLevel = accLevel;

      // Use fused yaw when available for tilt-compensated compass heading;
      // fall back to raw XY magnetometer azimuth otherwise.
      if (_data.hasRotation) {
        float hdg = fmodf(360.0f - _data.yawDeg, 360.0f);
        if (hdg < 0.0f) {
          hdg += 360.0f;
        }
        _data.compassHeadingDeg = hdg;
      } else {
        float hdg = atan2f(m.y, m.x) * RAD_TO_DEG;
        if (hdg < 0.0f) {
          hdg += 360.0f;
        }
        _data.compassHeadingDeg = hdg;
      }
      break;
    }

    case SH2_STEP_COUNTER:
      _data.stepCount = ev.un.stepCounter.steps;
      break;

    case SH2_STABILITY_CLASSIFIER:
      _data.stabilityClass = ev.un.stabilityClassifier.classification;
      break;

    case SH2_PERSONAL_ACTIVITY_CLASSIFIER: {
      const auto &pac = ev.un.personalActivityClassifier;
      _data.activityState = pac.mostLikelyState;
      if (pac.mostLikelyState < 10) {
        _data.activityConfidence = pac.confidence[pac.mostLikelyState];
      } else {
        _data.activityConfidence = 0;
      }
      break;
    }

    case SH2_SHAKE_DETECTOR: {
      uint16_t mask = ev.un.shakeDetector.shake;
      if (mask != 0) {
        char axes[4] = {0};
        uint8_t idx = 0;
        if (mask & SHAKE_X) axes[idx++] = 'X';
        if (mask & SHAKE_Y) axes[idx++] = 'Y';
        if (mask & SHAKE_Z) axes[idx++] = 'Z';
        snprintf(_data.lastEventText, sizeof(_data.lastEventText), "SHAKE %s!",
                 idx > 0 ? axes : "!");
        _data.lastEventMs = millis();
      }
      break;
    }

    case SH2_TAP_DETECTOR: {
      uint8_t flags = ev.un.tapDetector.flags;
      if (flags != 0) {
        bool isDouble = (flags & TAPDET_DOUBLE) != 0;
        snprintf(_data.lastEventText, sizeof(_data.lastEventText), "%s",
                 isDouble ? "DOUBLE TAP!" : "SINGLE TAP!");
        _data.lastEventMs = millis();
      }
      break;
    }

    default:
      break;
  }
}

void ImuManager::updateEulerFromQuaternion(float qr, float qi, float qj, float qk) {
  const float sqr = qr * qr;
  const float sqi = qi * qi;
  const float sqj = qj * qj;
  const float sqk = qk * qk;
  const float norm = sqi + sqj + sqk + sqr;

  if (norm < 1e-6f) {
    return;
  }

  float sinPitch = -2.0f * (qi * qk - qj * qr) / norm;
  if (sinPitch > 1.0f) sinPitch = 1.0f;
  if (sinPitch < -1.0f) sinPitch = -1.0f;

  _data.yawDeg = atan2f(2.0f * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr)) * RAD_TO_DEG;
  _data.pitchDeg = asinf(sinPitch) * RAD_TO_DEG;
  _data.rollDeg = atan2f(2.0f * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr)) * RAD_TO_DEG;

  float hdg = fmodf(360.0f - _data.yawDeg, 360.0f);
  if (hdg < 0.0f) {
    hdg += 360.0f;
  }
  _data.compassHeadingDeg = hdg;
}

void ImuManager::updateEventRate() {
  uint32_t now = millis();
  uint32_t elapsed = now - _rateWindowStartMs;
  if (elapsed >= 1000) {
    _data.eventsPerSec = (_rateWindowEvents * 1000.0f) / static_cast<float>(elapsed);
    _rateWindowStartMs = now;
    _rateWindowEvents = 0;
  }
}

const char *ImuManager::accuracyLabel(uint8_t level) {
  switch (level & 0x03) {
    case 0:  return "UNREL";
    case 1:  return "LOW";
    case 2:  return "MED";
    case 3:  return "HIGH";
    default: return "?";
  }
}

const char *ImuManager::stabilityLabel(uint8_t classification) {
  switch (classification) {
    case STABILITY_CLASSIFIER_ON_TABLE:   return "ON TABLE";
    case STABILITY_CLASSIFIER_STATIONARY: return "STATIONARY";
    case STABILITY_CLASSIFIER_STABLE:     return "STABLE";
    case STABILITY_CLASSIFIER_MOTION:     return "IN MOTION";
    default:                              return "UNKNOWN";
  }
}

const char *ImuManager::activityLabel(uint8_t pacState) {
  switch (pacState) {
    case PAC_IN_VEHICLE: return "VEHICLE";
    case PAC_ON_BICYCLE: return "BICYCLE";
    case PAC_ON_FOOT:    return "ON FOOT";
    case PAC_STILL:      return "STILL";
    case PAC_TILTING:    return "TILTING";
    case PAC_WALKING:    return "WALKING";
    case PAC_RUNNING:    return "RUNNING";
    case PAC_ON_STAIRS:  return "STAIRS";
    default:             return "DETECTING";
  }
}

const char *ImuManager::cardinalLabel(float headingDeg) {
  static const char *kDirs[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  float normalized = fmodf(headingDeg + 22.5f, 360.0f);
  if (normalized < 0.0f) {
    normalized += 360.0f;
  }
  int idx = static_cast<int>(normalized / 45.0f) & 0x07;
  return kDirs[idx];
}

const char *ImuManager::dominantFaceLabel(float gx, float gy, float gz) {
  const float ax = fabsf(gx);
  const float ay = fabsf(gy);
  const float az = fabsf(gz);

  if (az >= ax && az >= ay) {
    return (gz >= 0.0f) ? "FLAT UP (+Z)" : "INVERTED (-Z)";
  }
  if (ax >= ay && ax >= az) {
    return (gx >= 0.0f) ? "EDGE +X DOWN" : "EDGE -X DOWN";
  }
  return (gy >= 0.0f) ? "EDGE +Y DOWN" : "EDGE -Y DOWN";
}
