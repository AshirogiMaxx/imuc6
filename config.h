#pragma once

#include <Arduino.h>
#include "HWCDC.h"

// Always use the ESP32-C6 native USB-C port (Hardware CDC/JTAG) as SerialUSB,
// whether "USB CDC On Boot" is Disabled (board default) or Enabled in Arduino IDE.
#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  #define SerialUSB HWCDCSerial
#else
  extern HWCDC SerialUSB;
#endif

// ============================================================================
// UNIT Pulsar ESP32-C6 + Adafruit BNO08x (I2C) + SSD1306 OLED Configuration
// ============================================================================

// --- I2C Bus Pin Options on UNIT Pulsar ESP32-C6 ----------------------------
// Qwiic / STEMMA QT 4-pin connector on the Pulsar ESP32-C6:
//   SDA1 = D13 = GPIO 6
//   SCL1 = D11 = GPIO 7
// Standard Arduino Nano header I2C pins on the Pulsar ESP32-C6:
//   SDA  = A4  = GPIO 22
//   SCL  = A5  = GPIO 23
#define PULSAR_QWIIC_SDA   6
#define PULSAR_QWIIC_SCL   7
#define PULSAR_HEADER_SDA  22
#define PULSAR_HEADER_SCL  23

// Set to 1 to automatically probe Qwiic (GPIO 6/7) first, then fall back to
// Nano header (GPIO 22/23) if no I2C device responds on Qwiic.
// Set to 0 to force the explicit I2C_MANUAL_SDA / I2C_MANUAL_SCL pins below.
#define I2C_AUTO_PROBE     1
#define I2C_MANUAL_SDA     PULSAR_QWIIC_SDA
#define I2C_MANUAL_SCL     PULSAR_QWIIC_SCL

// 100 kHz is recommended for reliable BNO08x I2C clock-stretching on ESP32-C6.
// Both Wire and Adafruit_SSD1306 are locked to this speed so the OLED never
// switches bus frequency mid-transaction.
#define I2C_CLOCK_HZ       100000UL

// --- SSD1306 OLED Configuration ---------------------------------------------
#define OLED_WIDTH         128
#define OLED_HEIGHT        64    // Change to 32 if using a 128x32 SSD1306
#define OLED_RESET_PIN     -1    // Shared reset / no dedicated reset pin
#define OLED_ADDR_PRIMARY  0x3C
#define OLED_ADDR_ALT      0x3D

// --- Adafruit BNO08x Configuration ------------------------------------------
#define BNO08X_ADDR_PRIMARY 0x4A // Default Adafruit BNO08x I2C address
#define BNO08X_ADDR_ALT     0x4B // Address when DI / ADR solder jumper is closed
#define BNO08X_RESET_PIN    -1   // Set to a GPIO number if RST pin is wired

// --- External User Buttons (active LOW with internal INPUT_PULLUP) ----------
// Mapped to UNIT Pulsar ESP32-C6 GPIOs 21 (D7), 20 (D6), and 1 (A1/D15):
//   BTN_PREV_PIN (GPIO 21): Previous OLED page
//   BTN_NEXT_PIN (GPIO 20): Next OLED page
//   BTN_MODE_PIN (GPIO 1) : Short press = Home (Live Motion) / toggle Auto on Home
//                           Long press (>0.7s) = Toggle Auto-Cycle from any page
#define BTN_PREV_PIN 21
#define BTN_NEXT_PIN 20
#define BTN_MODE_PIN 1

// --- UNIT Pulsar ESP32-C6 Onboard RGB LED -----------------------------------
// Verified from Uelectronics/pulsar_esp32c6/pins_arduino.h:
//   RGB_BUILTIN = D2 = GPIO 8 (WS2812 RGB LED)
#ifndef RGB_BUILTIN
#define RGB_BUILTIN 8
#endif

#define ENABLE_STATUS_RGB_LED 1
#define RGB_LED_BRIGHTNESS    18  // Keep subtle (0..255)

// --- Timing & UI Settings ---------------------------------------------------
#define OLED_REFRESH_MS        45   // Fast real-time frame pacing (~10-20 FPS)
#define AUTO_CYCLE_INTERVAL_MS 5000 // Page hold time when Auto-Cycle is ON
#define BUTTON_DEBOUNCE_MS     40
#define BUTTON_LONG_PRESS_MS   700
#define EVENT_HIGHLIGHT_MS     2500 // How long SHAKE / TAP stays highlighted
#define IMU_RETRY_INTERVAL_MS  3000 // Retry interval if BNO08x not detected

// --- BNO08x SH-2 Report Intervals (microseconds) ----------------------------
// Tuned so all showcase features stay responsive without saturating 100kHz I2C
#define REPORT_US_ROTATION     25000UL   // 40 Hz - Smooth 3D Quaternion + Euler
#define REPORT_US_LINEAR_ACCEL 100000UL  // 10 Hz - Gravity-subtracted motion
#define REPORT_US_GRAVITY      100000UL  // 10 Hz - Isolated Earth 1g vector
#define REPORT_US_GYRO         100000UL  // 10 Hz - Calibrated angular rate
#define REPORT_US_MAG          100000UL  // 10 Hz - Calibrated magnetometer
#define REPORT_US_STEPS        200000UL  // 5 Hz  - Hardware step counter
#define REPORT_US_STABILITY    200000UL  // 5 Hz  - On-table/stationary/motion
#define REPORT_US_ACTIVITY     500000UL  // 2 Hz  - Personal activity classifier
#define REPORT_US_SHAKE        100000UL  // Event - Shake axis detector
#define REPORT_US_TAP          100000UL  // Event - Single/double tap detector
