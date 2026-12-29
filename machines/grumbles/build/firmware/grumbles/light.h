// A ring of SK6812 RGBW LEDs, warm white channel only. The chip's RMT unit makes the 800 kHz signal, so nothing waits for it.
#pragma once
#include "config.h"
#if LED_N
#include <Arduino.h>
static rmt_data_t s_led[LED_N * 32];
static bool light_begin() { return rmtInit(LED_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000); }      // 0.1 us per tick
static void light_write(uint8_t w) {                 // once a second even without a change: a glitch on the wire does not stay
  static int age = 0, last = -1;
  if ((w == last && ++age < 50) || (last >= 0 && !rmtTransmitCompleted(LED_PIN))) return;
  for (int i = 0; i < LED_N; i++) for (int k = 0; k < 32; k++) {              // green, red, blue, white; highest bit first
    bool one = k >= 24 && (w >> (31 - k) & 1); rmt_data_t &d = s_led[i * 32 + k];
    d.level0 = 1; d.duration0 = one ? 6 : 3; d.level1 = 0; d.duration1 = one ? 6 : 9;
  }
  rmtWriteAsync(LED_PIN, s_led, LED_N * 32); last = w; age = 0;
}
#else
static bool light_begin() { return false; }
static void light_write(uint8_t) {}
#endif
