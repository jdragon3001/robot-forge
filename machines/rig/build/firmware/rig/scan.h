// The scan of the photo turntable, one call per millisecond. No Arduino calls: the chip and the test compile this same file.
// The plate is counted in half steps of the 28BYJ-48 and only ever turns forward, so the play in its gears stays on one side.
#pragma once
#include <stdlib.h>      // labs: the Mac compiler does not bring it along by itself
#include <math.h>
#include <stdint.h>
#include "config.h"

static const int STEP_SLOW = 6, STEP_FAST = 2, STEP_RAMP = 40;   // ms per half step at the start and at speed, and steps between the two
static const int PLAY = 96;                                      // half steps back and forth before a scan, 8 degrees: takes up the gears' play (owners report up to 7)
static const float ARM_V = 8, ARM_A = 10;                        // deg/s and deg/s2 of the arm
static const int PRESS_MS = 90, HOLD_MS = 30000;                 // the key; how long the servo holds after a stop

enum Phase : uint8_t { IDLE, LEAD, HOME, BACK, FORTH, TURN, STILL, PRESS, AFTER, PARK, LOST, MIDDLE, TEST_MID, TEST_UP, TEST_BACK, PLATE };
static const char *const PHASE_NAME[] = {"ready", "starting", "arm to the first height", "taking up play", "taking up play", "turning", "waiting until still", "photo", "phone is saving", "parking the arm", "waiting for the phone", "middle position", "arm test: to the middle", "arm test: now it must RISE", "arm test: back", "plate test"};
static const float TEST_DEG = 6;                                 // the arm test: this much up from the middle, at a third of the speed
static const int SHOT_MS = 1500;                                 // interval timer: the picture may come this much after the beat
// The coils lie on the board in their firing order IN1..IN4 (blue, pink, yellow, orange), so neighbours overlap. Libraries that take pairs want 1-3-2-4.
// Eight half steps: which of IN1..IN4 are on (bit 0 = IN1)
static const uint8_t COIL[8] = {1, 3, 2, 6, 4, 12, 8, 9};

struct Scan {
  Phase phase = IDLE;
  long pos = 0, base = 0, goal = 0;         // half steps: now, at the start of the scan, wanted
  int photo = 0, presses = 0;               // photo: the one being made; presses: made in this scan
  int per = PER_RING;                       // photos in one turn
  int dir = LIFT_DIR; bool dir_known = false;                                  // which way a longer pulse lifts; the owner confirms it once
  bool phone = false, timer = false, key = false, coils = false, servo = false;
  float arm = RING_DEG[0], arm_goal = RING_DEG[0], arm_v = 0;                  // camera height, degrees
  int wait = 0, step_wait = 0, run = 0, hold = 0;
  int lead_ms = 10000, still_ms = 1000, after_ms = 1500, every_ms = 5000;      // every_ms: the interval timer of a phone without Bluetooth
  int32_t clock = 0, due = 0;               // ms since the plate first stood still, for that timer
};

// half steps from the start of the scan to photo i. Every second ring sits half a gap further on, as in forge/families/turntable.py
static int photos(const Scan &s) { return RINGS * s.per; }
static long photo_steps(const Scan &s, int i) {
  int ring = i / s.per, k = i % s.per; double turns = ring + (k + .5 * (ring % 2)) / s.per;
  return lround(turns * REV_NUM / REV_DEN);
}
static float arm_pulse_us(float deg, int dir) {
  float s = SERVO_CENTRE + dir * GEAR_RATIO * (deg - ARM_MID); s = s < 0 ? 0 : s > SERVO_TRAVEL ? SERVO_TRAVEL : s;
  return SERVO_US0 + s / SERVO_TRAVEL * (SERVO_US1 - SERVO_US0);
}
static void scan_stop(Scan &s) {             // at any moment: key up, coils off, arm held for a while so that nobody's phone drops
  s.phase = IDLE; s.key = s.coils = false; s.arm_goal = s.arm; s.arm_v = 0; s.run = 0; s.goal = s.pos; s.hold = HOLD_MS;
}
static bool scan_start(Scan &s, bool timer) {
  if (s.phase != IDLE || !s.dir_known || (!timer && !s.phone)) return false;
  s.timer = timer; s.phase = LEAD; s.wait = s.lead_ms; s.photo = s.presses = 0; return true;
}
static void scan_middle(Scan &s) { if (s.phase == IDLE) { s.phase = MIDDLE; s.servo = true; s.arm_goal = ARM_MID; } }
static void scan_arm_test(Scan &s) { if (s.phase == IDLE) { s.phase = TEST_MID; s.servo = true; s.arm_goal = ARM_MID; } }
static void scan_plate_test(Scan &s) { if (s.phase == IDLE) { s.phase = PLATE; s.goal = s.pos + 1019; } }      // a quarter turn, forwards like every other
static void scan_shutter(Scan &s) { if (s.phase == IDLE && s.phone) { s.key = true; s.wait = PRESS_MS; } }

static bool plate_there(Scan &s) {           // one step when it is time for one
  if (s.pos == s.goal) { s.run = 0; return true; }
  s.coils = true;
  if (--s.step_wait > 0) return false;
  long left = labs(s.goal - s.pos); s.pos += s.goal > s.pos ? 1 : -1; s.run++;
  long n = left < s.run ? left : s.run; s.step_wait = n >= STEP_RAMP ? STEP_FAST : STEP_SLOW - (int)((STEP_SLOW - STEP_FAST) * n / STEP_RAMP);
  return false;
}
static bool arm_there(Scan &s, float vmax = ARM_V) {
  float d = s.arm_goal - s.arm, dir = d < 0 ? -1 : 1, dt = .001f;
  if (fabsf(d) < .01f) { s.arm = s.arm_goal; s.arm_v = 0; return true; }
  float top = sqrtf(2 * ARM_A * fabsf(d)); if (top > vmax) top = vmax;
  s.arm_v = fminf(s.arm_v + ARM_A * dt, top); s.arm += dir * fminf(s.arm_v * dt, fabsf(d)); return false;
}
static void to_photo(Scan &s) { s.goal = s.base + photo_steps(s, s.photo); s.arm_goal = RING_DEG[s.photo / s.per]; s.phase = TURN; }
static void next(Scan &s) {                  // the photo is made: on to the next, or the last bit of the last turn
  if (++s.photo < photos(s)) { to_photo(s); return; }
  s.goal = s.base + lround((double)RINGS * REV_NUM / REV_DEN); s.arm_goal = RING_DEG[0]; s.phase = TURN;
}

static void scan_tick(Scan &s) {
  if (s.phase > LEAD && s.phase < PARK) s.clock++;
  switch (s.phase) {
    case IDLE:
      if (s.key && --s.wait <= 0) s.key = false;
      if (s.hold > 0 && --s.hold == 0) s.servo = false;
      return;
    case MIDDLE: arm_there(s); return;       // stays until Stop: the small gear goes on now
    case LEAD: if (--s.wait > 0) return; s.servo = true; s.arm_goal = RING_DEG[0]; s.phase = HOME; return;
    case HOME: if (!arm_there(s)) return; s.goal = s.pos - PLAY; s.phase = BACK; return;
    case BACK: if (!plate_there(s)) return; s.goal = s.pos + PLAY; s.phase = FORTH; return;
    case FORTH: if (!plate_there(s)) return; s.base = s.pos; to_photo(s); s.clock = 0; return;
    case TURN: {
      bool a = plate_there(s), b = arm_there(s); if (!a || !b) return;
      if (s.photo >= photos(s)) { s.coils = false; s.phase = PARK; return; }                  // back where it began
      s.phase = STILL; s.wait = s.still_ms;
      // timer: the camera fires on every beat or up to SHOT_MS after it. Leave after the first beat that finds the plate at rest; some timers skip beat 0, so photo 1 gets two.
      s.due = s.photo ? (s.clock + s.still_ms + s.every_ms - 1) / s.every_ms * s.every_ms + SHOT_MS : s.every_ms + SHOT_MS; return;
    }
    case STILL:
      if (s.timer) { if (s.clock < s.due) return; s.presses++; next(s); return; }
      if (--s.wait > 0) return;
      if (!s.phone) { s.coils = false; s.phase = LOST; return; }
      s.key = true; s.presses++; s.wait = PRESS_MS; s.phase = PRESS; return;
    case PRESS:
      if (!s.phone) { s.key = s.coils = false; s.presses--; s.phase = LOST; return; }
      if (--s.wait > 0) return;
      s.key = false; s.wait = s.after_ms; s.phase = AFTER; return;
    case AFTER: if (--s.wait <= 0) next(s); return;
    case LOST: if (s.phone) { s.phase = STILL; s.wait = 2000; } return;                    // the scan waits, it does not skip a photo
    case TEST_MID: if (arm_there(s, ARM_V / 3)) { s.arm_goal = ARM_MID + TEST_DEG; s.phase = TEST_UP; s.wait = 1500; } return;
    case TEST_UP: if (arm_there(s, ARM_V / 3) && --s.wait <= 0) { s.arm_goal = ARM_MID; s.phase = TEST_BACK; } return;
    case TEST_BACK: if (arm_there(s, ARM_V / 3)) { s.hold = HOLD_MS; s.phase = IDLE; } return;
    case PLATE: if (plate_there(s)) { s.coils = false; s.phase = IDLE; } return;
    case PARK: s.hold = 2000; s.phase = IDLE; return;                                      // the arm is at its lowest: the servo may rest
  }
}
static uint8_t coils_now(const Scan &s) { return s.coils ? COIL[((s.pos % 8) + 8) % 8] : 0; }

// ---- text commands, the same on USB, on the page and in the test
#include <stdio.h>
#include <string.h>
static bool scan_line(Scan &s, const char *l, char *out, size_t n) {
  int v = 0; char w[12] = ""; sscanf(l, "%11s %d", w, &v);
  if (!strcmp(w, "start")) snprintf(out, n, scan_start(s, false) ? "ok" : !s.dir_known ? "first do the arm test" : s.phone ? "busy" : "pair the phone first: Bluetooth settings, Orbit");
  else if (!strcmp(w, "timer")) { if (v >= 5 && v <= 20) s.every_ms = v * 1000; snprintf(out, n, scan_start(s, true) ? "ok" : !s.dir_known ? "first do the arm test" : "busy"); }
  else if (!strcmp(w, "stop")) { scan_stop(s); snprintf(out, n, "ok"); }
  else if (!strcmp(w, "middle")) { scan_middle(s); snprintf(out, n, s.phase == MIDDLE ? "ok" : "stop first"); }
  else if (!strcmp(w, "test")) { scan_arm_test(s); snprintf(out, n, s.phase == TEST_MID ? "ok" : "stop first"); }
  else if (!strcmp(w, "plate")) { scan_plate_test(s); snprintf(out, n, s.phase == PLATE ? "ok" : "stop first"); }
  else if (!strcmp(w, "rose") || !strcmp(w, "sank")) {
    if (s.phase != IDLE) { snprintf(out, n, "stop first"); return true; }
    if (*w == 's') { s.dir = -s.dir; s.arm = s.arm_goal = 2 * ARM_MID - s.arm; }        // same servo place, read the other way round
    s.dir_known = true; snprintf(out, n, "ok");
  }
  else if (!strcmp(w, "per")) { if (s.phase == IDLE && v >= 8 && v <= 48) { s.per = v; snprintf(out, n, "ok"); } else snprintf(out, n, "8 to 48, and only when it is not running"); }
  else if (!strcmp(w, "photo")) { scan_shutter(s); snprintf(out, n, s.key ? "click" : "no phone, or busy"); }
  else if (!strcmp(w, "still")) { if (v >= 200 && v <= 10000) s.still_ms = v; snprintf(out, n, "ok"); }
  else if (!strcmp(w, "after")) { if (v >= 300 && v <= 20000) s.after_ms = v; snprintf(out, n, "ok"); }
  else if (!strcmp(w, "status")) snprintf(out, n, "%s|%d|%d|%d|%d|%.1f|%d|%d", PHASE_NAME[s.phase], s.photo, photos(s), s.photo < photos(s) ? s.photo / s.per + 1 : RINGS, s.phone, s.arm, s.per, s.dir_known);
  else return false;
  return true;
}
// the test: "T <ms> <phone 0|1>" runs the scan that long and reports every change of coils, key, phase and servo pulse inside it
static void scan_test(Scan &s, const char *l, void (*say)(const char *), void (*act)() = nullptr) {
  int ms = 0, phone = 0; sscanf(l, "T %d %d", &ms, &phone); s.phone = phone; char b[96]; static int last = -1; static uint32_t t = 0;
  for (int i = 0; i < ms; i++) {
    scan_tick(s); t++; int now = coils_now(s) | s.key << 4 | s.phase << 5 | s.servo << 9 | (int)arm_pulse_us(s.arm, s.dir) << 10;
    if (act) act();
    if (now != last) { last = now; snprintf(b, sizeof b, "c %lu %d %d %d %d %.1f", (unsigned long)t, coils_now(s), s.key, s.phase, s.servo, arm_pulse_us(s.arm, s.dir)); say(b); }
  }
  snprintf(b, sizeof b, "t %lu %d %d", (unsigned long)t, s.phase, s.photo); say(b);
}
