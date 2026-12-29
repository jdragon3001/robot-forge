// Servo pulses. A pin is held low from the first line of setup() until its joint has a valid angle, so nothing twitches at boot.
// MCPWM gives 12 outputs on the ESP32 and ESP32-S3 (the S3's LEDC has only 8). A new width starts with a new 20 ms frame, never mid-pulse.
#pragma once
#include <soc/soc_caps.h>
#include "config.h"
static const uint32_t TICKS_PER_US = 2;
static bool s_board = true;                            // the servo board answers

#if SERVO_I2C                                          // a PCA9685 on the two data wires: JOINT[].pin is its socket. Its outputs stay off from power-up until they are written.
#include <Wire.h>
static uint16_t s_half[16]; static bool s_sleeping = true;
static bool pca(uint8_t reg, uint8_t v) { Wire.beginTransmission(0x40); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0; }
static void servos_begin() {}
static void servo_write(int j, uint16_t half_us) { s_half[JOINT[j].pin] = half_us; }
static void servos_show() {                            // all 16 in one message, so every servo turns in the same frame: 1.6 ms
  static int again = 0;
  if (s_sleeping) {                                    // not there yet, or it lost its power for a moment
    if (again++ % 50) return;
    if (!(s_board = pca(0x00, 0x30) && pca(0xFE, 121) && pca(0x01, 0x04) && pca(0x00, 0x20))) return;      // 50 Hz, outputs driven both ways, registers count up by themselves
    delay(1); s_sleeping = false;
  }
  Wire.beginTransmission(0x40); Wire.write(0x06);
  for (int k = 0; k < 16; k++) {
    uint16_t on = k * 160, off = (on + (uint32_t)s_half[k] * 4096 / 40000) & 4095;                       // each socket starts a little later, so that the servos do not all pull at once
    Wire.write(on & 255); Wire.write(on >> 8); Wire.write(off & 255); Wire.write(s_half[k] ? off >> 8 : 0x10);
  }
  s_board = Wire.endTransmission() == 0; if (!s_board) { s_sleeping = true; again = 1; return; }
  if (++again % 50 == 0) { Wire.beginTransmission(0x40); Wire.write(0); if (Wire.endTransmission(false) == 0 && Wire.requestFrom(0x40, 1) == 1 && Wire.read() & 0x10) { s_sleeping = true; again = 0; } }      // asleep means it was restarted
}
#elif SOC_MCPWM_SUPPORTED
#include <driver/mcpwm_prelude.h>
static mcpwm_cmpr_handle_t s_cmp[NJ];
static mcpwm_gen_handle_t s_gen[NJ];
static bool s_live[NJ];

static void servos_begin() {
  static_assert(NJ <= 12, "MCPWM has 12 outputs");
  mcpwm_timer_handle_t timer = nullptr; mcpwm_oper_handle_t oper = nullptr;
  for (int j = 0; j < NJ; j++) {
    int group = j / 6;
    if (j % 6 == 0) {
      mcpwm_timer_config_t t = {}; t.group_id = group; t.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT; t.resolution_hz = TICKS_PER_US * 1000000;
      t.count_mode = MCPWM_TIMER_COUNT_MODE_UP; t.period_ticks = 20000 * TICKS_PER_US;
      ESP_ERROR_CHECK(mcpwm_new_timer(&t, &timer));
    }
    if (j % 2 == 0) {
      mcpwm_operator_config_t o = {}; o.group_id = group;
      ESP_ERROR_CHECK(mcpwm_new_operator(&o, &oper)); ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));
    }
    mcpwm_comparator_config_t c = {}; c.flags.update_cmp_on_tez = true;
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &c, &s_cmp[j]));
    mcpwm_generator_config_t g = {}; g.gen_gpio_num = (gpio_num_t)JOINT[j].pin;
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &g, &s_gen[j]));
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(s_gen[j], 0, true));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(s_cmp[j], 1500 * TICKS_PER_US));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(s_gen[j], MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(s_gen[j], MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmp[j], MCPWM_GEN_ACTION_LOW)));
    if (j % 6 == 5 || j == NJ - 1) { ESP_ERROR_CHECK(mcpwm_timer_enable(timer)); ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP)); }
  }
}
static void servo_write(int j, uint16_t half_us) {     // 0 = off, held low
  if (half_us) mcpwm_comparator_set_compare_value(s_cmp[j], half_us);
  if ((half_us != 0) != s_live[j]) { s_live[j] = half_us != 0; mcpwm_generator_set_force_level(s_gen[j], s_live[j] ? -1 : 0, true); }
}
#else                                                  // ESP32-S2 (8 outputs) and C3 (6): LEDC
static const int BITS = 14;
static void servos_begin() {
  static_assert(NJ <= SOC_LEDC_CHANNEL_NUM, "this chip has too few PWM outputs for the joints");
  for (int j = 0; j < NJ; j++) { ledcAttach(JOINT[j].pin, 50, BITS); ledcWrite(JOINT[j].pin, 0); }
}
static void servo_write(int j, uint16_t half_us) { ledcWrite(JOINT[j].pin, (uint32_t)half_us * (1 << BITS) / 40000); }
#endif
#if !SERVO_I2C
static void servos_show() {}
#endif
