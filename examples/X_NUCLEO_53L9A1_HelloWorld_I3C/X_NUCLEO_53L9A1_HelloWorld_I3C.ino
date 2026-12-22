/*
   @file    X_NUCLEO_53L9A1_HelloWorld_I3C.ino
   @author  STMicroelectronics
   @brief   Ranging with the X-NUCLEO-53L9A1, based on the VL53L9CX ToF
            sensor, over I3C, using SETDASA to assign a known dynamic address.
 *******************************************************************************
   Copyright (c) 2026, STMicroelectronics
   All rights reserved.

   This software component is licensed by ST under BSD 3-Clause license,
   the "License"; You may not use this file except in compliance with the
   License. You may obtain a copy of the License at:
                          opensource.org/licenses/BSD-3-Clause

 *******************************************************************************
*/

#include "VL53L9Sensor.h"
#include <math.h>

/* Dynamic address handed to the sensor, must be free on the bus. */
#define VL53L9_DYNAMIC_ADDRESS 0x30

/* XSHUT resets the device in begin(). Set it to -1 if D1 is used by Serial:
   the device can then be booted only after a power-up. */
#define VL53L9_XSHUT_PIN  D1

#define VL53L9_USECASE    VL53L9_USECASE_AF
#define VL53L9_BINNING    2

/* Raw frame size in bytes for the chosen binning, with DSS enabled (largest layout). */
#if VL53L9_BINNING == 2
  #define RAW_BUFFER_SIZE 14842
#elif VL53L9_BINNING == 4
  #define RAW_BUFFER_SIZE 3844
#elif VL53L9_BINNING == 6
  #define RAW_BUFFER_SIZE 1738
#elif VL53L9_BINNING == 8
  #define RAW_BUFFER_SIZE 880
#elif VL53L9_BINNING == 12
  #define RAW_BUFFER_SIZE 516
#elif VL53L9_BINNING == 24
  #define RAW_BUFFER_SIZE 204
#else
  #error "Unsupported VL53L9_BINNING value"
#endif

VL53L9Sensor sensor(&I3C, VL53L9_XSHUT_PIN);

static uint8_t raw_buffer[RAW_BUFFER_SIZE];
static uint16_t raw_size;
static uint8_t raw_width, raw_height;
/* Widest map, reached at binning 2. */
#define MAP_MAX_WIDTH 54U

/* 1: redraw the map in place with ANSI escape codes (Tera Term, PuTTY...).
   0: plain scrolling output, for the Arduino IDE Serial Monitor. */
#ifndef VL53L9_ANSI_TERMINAL
  #define VL53L9_ANSI_TERMINAL 1
#endif

#if VL53L9_ANSI_TERMINAL
  #define ANSI_CLEAR_SCREEN "\033[2J\033[H"
  #define ANSI_MAP_ORIGIN   "\033[2;1H" /* line 1 keeps the startup message */
  #define ANSI_CLEAR_EOL    "\033[K"
#else
  #define ANSI_CLEAR_SCREEN ""
  #define ANSI_MAP_ORIGIN   ""
  #define ANSI_CLEAR_EOL    ""
#endif

/* Pixel validity thresholds derived from the frame metadata. */
typedef struct {
  float k_main;
  float k_short;
  float th_main;
  float th_short;
  uint16_t max_mm;
  bool ok;
} conf_params_t;

static void halt(const char *msg)
{
  Serial.println(msg);
  while (1) {}
}

/* Prints the error code and the device status, then stops. */
static void halt_status(const char *msg, int ret)
{
  vl53l9_status_t status = {};

  Serial.print(msg);
  Serial.print(", error ");
  Serial.println(ret);

  if (sensor.getStatus(&status) != VL53L9_ERROR_NONE) {
    halt("  unable to retrieve status");
  }

  Serial.print("  fsm ");
  Serial.print(status.fsm);
  Serial.print(", command ");
  Serial.print(status.command);
  Serial.print(", firmware ");
  Serial.println(status.firmware);
  Serial.print("  errors: vhv_ov ");
  Serial.print(status.error.vhv_overvoltage);
  Serial.print(", vhv_uv ");
  Serial.print(status.error.vhv_undervoltage);
  Serial.print(", spad_overload ");
  Serial.print(status.error.spad_supply_overload);
  Serial.print(", hvboost ");
  Serial.print(status.error.hvboost_limit);
  Serial.print(", sof_blanking ");
  Serial.print(status.error.sof_outside_blanking);
  Serial.print(", pll_lock ");
  Serial.print(status.error.pll_lock);
  Serial.print(", ref_array ");
  Serial.print(status.error.ref_array);
  Serial.print(", internal_fw ");
  Serial.println(status.error.internal_fw);
  halt("halted");
}

static uint32_t shots(uint8_t lsb, uint8_t mid, uint8_t msb)
{
  return (uint32_t)lsb | ((uint32_t)mid << 8) | ((uint32_t)msb << 16);
}

static conf_params_t get_conf_params(const vl53l9_meta_t *m)
{
  conf_params_t p = {};
  uint32_t s45 = shots(m->nb_shot_step4_5_lsb, m->nb_shot_step4_5_mid, m->nb_shot_step4_5_msb);
  uint32_t s6 = shots(m->nb_shot_step6_lsb, m->nb_shot_step6_mid, m->nb_shot_step6_msb);
  uint32_t s7 = shots(m->nb_shot_step7_lsb, m->nb_shot_step7_mid, m->nb_shot_step7_msb);

  if (s7 == 0U) {
    return p;
  }

  float amb = (float)(1UL << m->ambient_attenuation) / ((float)s7 * 64.0f);
  float step_gain = (m->nb_step == 7U) ? 4.0f : 8.0f;

  p.k_main = (float)s45 * step_gain * amb;
  p.k_short = (float)s6 * step_gain * amb;
  p.th_main = (m->nb_step == 7U) ? 3.8707f : 3.8f;
  p.th_short = 3.5185f;
  p.max_mm = (m->nb_step == 6U) ? 8500U : 8800U;
  p.ok = true;
  return p;
}

static bool is_valid(const vl53l9_frame_t &frame, uint16_t i, const conf_params_t &p)
{
  uint16_t d = frame.p_distance[i].value;
  if ((d == 0U) || (d > p.max_mm)) {
    return false;
  }

  /* The flag bit tells whether the pixel comes from the main or the short step. */
  bool main_step = frame.p_distance[i].flag;
  float amp = 1.4f * (float)frame.p_amplitude[i];
  float amb = (float)frame.p_ambient[i] * (main_step ? p.k_main : p.k_short);
  float den = amp + amb;
  if (den <= 0.0f) {
    return false;
  }

  return (amp / sqrtf(den)) > (main_step ? p.th_main : p.th_short);
}

/* Prints the distance map as ASCII art: near is dense, invalid pixels are blank. */
static void print_frame(const vl53l9_frame_t &frame)
{
  static const char palette[] = "@%#*+=-:.";
  const uint8_t levels = sizeof(palette) - 1U;
  const uint16_t n = (uint16_t)raw_width * raw_height;
  conf_params_t p = get_conf_params(frame.p_metadata);
  uint16_t lo = UINT16_MAX;
  uint16_t hi = 0U;

  if (!p.ok) {
    Serial.println("invalid frame metadata");
    return;
  }

  for (uint16_t i = 0; i < n; i++) {
    if (is_valid(frame, i, p)) {
      uint16_t d = frame.p_distance[i].value;
      if (d < lo) {
        lo = d;
      }
      if (d > hi) {
        hi = d;
      }
    }
  }

  /* Each pixel is printed twice since a character is about twice as tall as wide. */
  char line[(2U * MAP_MAX_WIDTH) + 1U];
  for (uint8_t y = 0; y < raw_height; y++) {
    uint8_t c = 0;
    for (uint8_t x = 0; x < raw_width; x++) {
      uint16_t i = (uint16_t)y * raw_width + x;
      char ch = ' ';
      if ((hi >= lo) && is_valid(frame, i, p)) {
        uint32_t range = (uint32_t)(hi - lo) + 1U;
        ch = palette[((uint32_t)(frame.p_distance[i].value - lo) * levels) / range];
      }
      line[c++] = ch;
      line[c++] = ch;
    }
    line[c] = '\0';
    Serial.println(line);
  }

  Serial.println();
}

void setup()
{
  Serial.begin(921600);
  while (!Serial) {}

  Serial.println("=== VL53L9 SETDASA ===");

#if defined(I3C_SDA) && defined(I3C_SCL)
  if (!I3C.begin(I3C_SDA, I3C_SCL, 1000000U)) {
#else
  if (!I3C.begin(1000000U)) {
#endif
    halt("I3C.begin() failed");
  }

  /* Configures the pins and resets the device: it must be reset and powered before
     the dynamic address assignment. */
  sensor.begin();

  if (!I3C.resetDynamicAddresses()) {
    halt("resetDynamicAddresses() failed");
  }

  if (!I3C.assignDynamicAddress(sensor.getStaticAddress(), VL53L9_DYNAMIC_ADDRESS)) {
    halt("assignDynamicAddress() failed");
  }

  /* Tells the library which dynamic address the device answers at. */
  if (sensor.setDynAddress(VL53L9_DYNAMIC_ADDRESS) != VL53L9_ERROR_NONE) {
    halt("setDynAddress() failed");
  }

  /* Boots the device and uploads the firmware patch. */
  if (sensor.init() != VL53L9_ERROR_NONE) {
    halt("sensor.init() failed");
  }

  if (!I3C.setClock(12500000)) {
    halt("setClock() failed");
  }

  vl53l9_profile_t profile = g_ranging_profiles[VL53L9_USECASE];
  profile.binning = VL53L9_BINNING;

  if (VL53L9Sensor::getRawBufferSize(profile.binning, profile.dss, &raw_size) != VL53L9_ERROR_NONE) {
    halt("getRawBufferSize() failed");
  }

  if (raw_size > RAW_BUFFER_SIZE) {
    halt("RAW_BUFFER_SIZE too small for the selected profile");
  }

  if (VL53L9Sensor::getResolution(profile.binning, &raw_width, &raw_height) != VL53L9_ERROR_NONE) {
    halt("getResolution() failed");
  }

  if (raw_width > MAP_MAX_WIDTH) {
    halt("MAP_MAX_WIDTH too small for the selected profile");
  }

  /* The raw frame keeps extra rows: derive the raw height from the pixel count.
     Each pixel takes 6 bytes (depth, amplitude, ambient), plus half a byte of DSS index. */
  uint32_t bytes_x2 = (profile.dss != VL53L9_DSS_DISABLE) ? 13U : 12U;
  uint16_t raw_pixels = (uint16_t)((((uint32_t)raw_size - VL53L9_STATUS_SIZE) * 2U) / bytes_x2);
  raw_height = (uint8_t)(raw_pixels / raw_width);

  int ret = sensor.setProfile(&profile);
  if (ret != VL53L9_ERROR_NONE) {
    halt_status("setProfile() failed", ret);
  }

  ret = sensor.setSyncMode(VL53L9_SYNC_MANUAL);
  if (ret != VL53L9_ERROR_NONE) {
    halt_status("setSyncMode() failed", ret);
  }

  ret = sensor.start();
  if (ret != VL53L9_ERROR_NONE) {
    halt_status("start() failed", ret);
  }

  Serial.print(ANSI_CLEAR_SCREEN);
  Serial.print("VL53L9 ready, raw map ");
  Serial.print(raw_width);
  Serial.print("x");
  Serial.println(raw_height);
}

void loop()
{
  uint8_t ready = 0;
  vl53l9_frame_t frame = {};

  if (sensor.triggerFrame() != VL53L9_ERROR_NONE) {
    Serial.println("triggerFrame() failed");
    return;
  }

  uint32_t deadline = millis() + 1000U;
  while (ready == 0U) {
    if (sensor.pollFrame(&ready) != VL53L9_ERROR_NONE) {
      Serial.println("pollFrame() failed");
      return;
    }
    if ((int32_t)(millis() - deadline) >= 0) {
      Serial.println("frame timeout");
      return;
    }
  }

  if (sensor.getFrame(raw_buffer, raw_size) != VL53L9_ERROR_NONE) {
    Serial.println("getFrame() failed");
    return;
  }

  if (VL53L9Sensor::parseFrame(raw_buffer, raw_size, &frame) != 0) {
    Serial.println("parseFrame() failed");
    return;
  }

  /* Frame rate measured between two consecutive frames. */
  static uint32_t last_ms = 0U;
  uint32_t now_ms = millis();
  uint32_t period_ms = now_ms - last_ms;
  last_ms = now_ms;

  Serial.print(ANSI_MAP_ORIGIN);
  Serial.print("fps ");
  Serial.print((period_ms != 0U) ? (1000.0f / (float)period_ms) : 0.0f, 1);
  Serial.println(ANSI_CLEAR_EOL);
  print_frame(frame);
}
