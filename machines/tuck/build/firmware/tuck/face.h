// Two eyes on a 128x64 SSD1306. They blink, look where the robot turns, and show its mood. Runs in its own slow task.
#pragma once
#include <Adafruit_SSD1306.h>
#include "brain.h"
static Adafruit_SSD1306 oled(128, 64, &Wire, -1, 400000, 400000);
static bool s_oled = false;
enum Mood { HAPPY, CALM, SLEEPY, DIZZY, CURIOUS };

static bool face_begin() { s_oled = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false); if (s_oled) { oled.setRotation(OLED_ROT); oled.setTextColor(SSD1306_WHITE); } return s_oled; }
static void face_text(const char *a, const char *b, const char *c) {
  if (!s_oled) return;
  oled.clearDisplay(); oled.setTextSize(1); oled.setCursor(0, 0); oled.println(a); oled.setTextSize(1); oled.setCursor(0, 20); oled.println(b);
  oled.setCursor(0, 42); oled.println(c); oled.display();
}
static void face_dark() { if (s_oled) { oled.clearDisplay(); oled.display(); oled.ssd1306_command(SSD1306_DISPLAYOFF); } }
static void eye(int x, int y, Mood m, float open) {
  const int w = 30, h = m == CURIOUS ? 44 : 36;
  if (m == DIZZY) { for (int k = -1; k < 2; k++) { oled.drawLine(x - 12 + k, y - 12, x + 12 + k, y + 12, 1); oled.drawLine(x - 12 + k, y + 12, x + 12 + k, y - 12, 1); } return; }
  int H = max(3, (int)(h * open)); oled.fillRoundRect(x - w / 2, y - H / 2, w, H, min(10, H / 2), 1);
  if (m == HAPPY && open > .6f) oled.fillCircle(x, y + h / 2 + 8, 20, 0);          // cheek pushes the eye up
  if (m == SLEEPY) oled.fillRect(x - w / 2, y - h / 2, w, h / 2 + 2, 0);           // heavy lid
  if (FACE_EYES == 3 && m != HAPPY && m != SLEEPY) { int in = x < 64 ? 1 : -1, t = y - h / 2 - 1; oled.fillTriangle(x - in * (w / 2 + 1), t, x + in * (w / 2 + 1), t, x + in * (w / 2 + 1), y + 1, 0); }      // brows pulled down to the middle: grumpy
  if (FACE_EYES == 1 && m == CALM) oled.fillRect(x - w / 2, y - h / 2, w, h / 3, 0);          // heavy lids
  if (open > .6f && m != SLEEPY) oled.fillRoundRect(x + 3, y - H / 2 + 6, 7, 7, 3, 0);
}
static void face_draw(const Brain &b, uint32_t ms) {
  if (!s_oled) return;
  static uint32_t next_blink = 3000; static float look = 0;
  Mood m = b.mode == M_FALLEN ? DIZZY : b.mode == M_LOWBATT || b.mode == M_OFF ? SLEEPY : b.mode == M_WALK ? HAPPY : (ms / 9000) % 3 == 2 ? CURIOUS : CALM;
  if (FACE_EYES == 2 && m == CALM) m = HAPPY;
  float side = b.wz * 12;
#if FIXED_BASE
  static uint32_t looks = 0;
  if (b.looks != looks) { looks = b.looks; if ((int32_t)(ms - next_blink) < 0) next_blink = ms; }             // a blink as the head sets off, as people do
  if (b.look) side = 25 * (b.aim[J_PAN] - b.q[J_PAN]); else if (b.l_len) side = 40 * (b.l_to[0] - b.q[J_PAN]);     // the eyes get there before the head
  if (!strcmp(POSE_NAME[b.pose], "sleep") && b.rest < 0) m = SLEEPY;
#endif
  look += .3f * (clampf(side, -14, 14) - look);                              // wz > 0 turns to the robot's left, which is the right side of the glass for whoever looks at it
  float open = 1; int32_t t = ms - next_blink;
  if (t >= 0) { open = fabsf(t - 90) / 90.f; if (t > 180) { next_blink = ms + 1800 + esp_random() % 3500; open = 1; } }
  int bob = m == HAPPY ? (int)(2 * sinf(ms * .012f)) : 0;
  oled.clearDisplay(); eye(38 + (int)look, 30 + bob, m, open); eye(90 + (int)look, 30 + bob, m, open);
  if (b.mode == M_LOWBATT) { oled.drawRect(52, 54, 22, 9, 1); oled.fillRect(74, 57, 2, 3, 1); oled.fillRect(54, 56, 3, 5, 1); }
  oled.display();
}
