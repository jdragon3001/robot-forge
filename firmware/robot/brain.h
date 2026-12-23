// The robot's motion maths. No Arduino calls: the chip, the Mac and the check all compile this same file.
// Angles are radians from the design pose (every joint 0), as in the CAD. x forward, y left, z up.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "config.h"

static const float TICK = 0.02f, G0 = 9.81f, RAD = 57.2957795f;
static const float FILTER_TAU = 0.5f;       // s, how slowly the accelerometer corrects the gyro
static const float POSE_RATE = 3.0f;        // rad/s between poses
static const float SIT_RATE = 0.8f;         // rad/s, sitting down on a flat battery: slow, so it draws little
static const float JUMP_RATE = 40.0f;       // rad/s, faster than any gait asks: catches a wild target
static const float BLEND_S = 0.4f;          // pose to gait
static const float RAMP_S = 0.3f;           // stick to full speed
static const float TILT_COS = 0.574f;       // 55 degrees: fallen, or turned over in a hand
static const int START_GAP = 8;             // ticks between switching on one servo and the next

enum Mode : uint8_t { M_OFF, M_START, M_POSE, M_WALK, M_LOWBATT, M_FALLEN };
static const char *const MODE_NAME[] = {"off", "start", "pose", "walk", "lowbatt", "fallen"};

struct Sense { float acc[3], gyro[3]; float vbat; bool imu; };   // IMU chip axes; m/s2, rad/s, V

struct Brain {
  Mode mode = M_OFF;
  float q[NJ] = {}, trim[NJ] = {};          // commanded angle (rad); trim (servo degrees)
  bool on[NJ] = {};
  float g[3] = {0, 0, -1}, w[3] = {}, bias[3] = {};   // unit gravity and turn rate, body axes
  bool g_known = false;
  int pose = POSE_STAND, n = 0, tilt_n = 0, drop_n = 0, calm_n = 0, low_n = 0, idle_n = 0;
  float cmd_vx = 0, cmd_wz = 0, vx = 0, wz = 0; int cmd_left = 0;
  float vbat = 0, blend = 1, from[NJ] = {};
  uint32_t faults = 0;
#if HAS_WALK
  walk_state ws = {};
#endif
};

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline float toward(float v, float to, float step) { return v + clampf(to - v, -step, step); }

// ---- the one place where a joint angle becomes a servo pulse
static float joint_pulse_us(int j, float q, float trim_deg) {
  const JointCfg &c = JOINT[j];
  float deg = c.centre + c.sign * q * RAD + trim_deg;
  return clampf(c.us0 + deg / c.travel * (c.us1 - c.us0), c.us0, c.us1);
}

static void brain_drive(Brain &b, float vx, float wz, float hold_s) {
  b.cmd_vx = clampf(vx, -VX_MAX, VX_MAX); b.cmd_wz = clampf(wz, -WZ_MAX, WZ_MAX); b.cmd_left = (int)(hold_s / TICK);
}
static void brain_pose(Brain &b, int p) {
  b.pose = p; b.cmd_vx = b.cmd_wz = 0; b.cmd_left = 0;
  if (b.mode == M_WALK) b.mode = M_POSE;
}
static void brain_start(Brain &b) {          // wake up standing, one servo after another
  b.mode = M_START; b.n = 0; b.low_n = 0; b.pose = POSE_STAND; b.vx = b.wz = 0;
  for (int j = 0; j < NJ; j++) { b.on[j] = false; b.q[j] = POSE[POSE_STAND][j]; }
}
static void brain_off(Brain &b, Mode m) { b.mode = m; b.calm_n = 0; for (int j = 0; j < NJ; j++) b.on[j] = false; }

static void brain_feel(Brain &b, const Sense &s) {
  if (!s.imu) { b.g[0] = b.g[1] = 0; b.g[2] = -1; b.w[0] = b.w[1] = b.w[2] = 0; b.g_known = false; b.drop_n = 0; return; }
  float a[3], w[3], n = 0;
  for (int i = 0; i < 3; i++) {
    a[i] = w[i] = 0;
    for (int k = 0; k < 3; k++) { a[i] += IMU_R[i][k] * s.acc[k]; w[i] += IMU_R[i][k] * s.gyro[k]; }
    n += a[i] * a[i];
  }
  n = sqrtf(n);
  bool still = b.mode != M_WALK && fabsf(n / G0 - 1) < .05f && fabsf(w[0]) < .15f && fabsf(w[1]) < .15f && fabsf(w[2]) < .15f;
  for (int i = 0; i < 3; i++) {
    if (still) b.bias[i] = clampf(b.bias[i] + (w[i] - b.bias[i]) * TICK, -.12f, .12f);
    b.w[i] = w[i] - b.bias[i];
  }
  if (!b.g_known && n > 1) { for (int i = 0; i < 3; i++) b.g[i] = -a[i] / n; b.g_known = true; }
  const float *g = b.g, *r = b.w;            // gravity seen from a turning body: dg/dt = g x w
  float d[3] = {g[1] * r[2] - g[2] * r[1], g[2] * r[0] - g[0] * r[2], g[0] * r[1] - g[1] * r[0]};
  float trust = n > 1 ? TICK / FILTER_TAU * clampf(1 - fabsf(n / G0 - 1) / .4f, 0, 1) : 0, m = 0;
  for (int i = 0; i < 3; i++) { b.g[i] += d[i] * TICK; b.g[i] += trust * (-a[i] / (n > 1 ? n : 1) - b.g[i]); m += b.g[i] * b.g[i]; }
  m = sqrtf(m); for (int i = 0; i < 3; i++) b.g[i] /= m;
  b.drop_n = n < .35f * G0 ? b.drop_n + 1 : 0;
}

static void brain_tick(Brain &b, const Sense &s) {
  brain_feel(b, s);

  // things that stop the robot, most urgent first
  b.tilt_n = b.g[2] > -TILT_COS ? b.tilt_n + 1 : 0;
  if (b.mode != M_OFF && b.mode != M_FALLEN && (b.tilt_n >= 10 || b.drop_n >= 4)) brain_off(b, M_FALLEN);
  if (s.vbat > 2.5f) {                       // below that nothing is wired, or it runs from USB
    b.vbat = b.vbat < 1 ? s.vbat : b.vbat + (s.vbat - b.vbat) * TICK;
    b.low_n = b.vbat < VBAT_LOW ? b.low_n + 1 : 0;
    if (b.low_n >= 150 && (b.mode == M_POSE || b.mode == M_WALK)) { b.mode = M_LOWBATT; b.n = 0; }
  }

  float want[NJ], rate = POSE_RATE;
  for (int j = 0; j < NJ; j++) want[j] = b.q[j];
  bool go = HAS_WALK && b.cmd_left > 0 && (b.cmd_vx != 0 || b.cmd_wz != 0);
  if (b.cmd_left > 0) b.cmd_left--; else go = false;

  switch (b.mode) {
    case M_OFF: return;
    case M_FALLEN: {
      bool calm = b.g[2] < -.9f && b.drop_n == 0 && fabsf(b.w[0]) + fabsf(b.w[1]) + fabsf(b.w[2]) < .3f;
      if ((b.calm_n = calm ? b.calm_n + 1 : 0) >= 100) brain_start(b);   // set down, level and still for 2 s
      return;
    }
    case M_START:
      if (b.n % START_GAP == 0 && b.n / START_GAP < NJ) b.on[b.n / START_GAP] = true;
      if (++b.n > (NJ - 1) * START_GAP + 25) b.mode = M_POSE;
      return;
    case M_LOWBATT: {                        // sit, then let go. Only a charged battery or a restart ends this.
      bool there = true; rate = SIT_RATE;
      for (int j = 0; j < NJ; j++) { want[j] = POSE[POSE_SIT][j]; there &= fabsf(b.q[j] - want[j]) < .01f; }
      if (there && ++b.n > 50) for (int j = 0; j < NJ; j++) b.on[j] = false;
      if (b.vbat > VBAT_LOW + VBAT_BACK) { brain_start(b); return; }
      break;
    }
    case M_POSE:
      for (int j = 0; j < NJ; j++) want[j] = POSE[b.pose][j];
#if HAS_WALK
      if (go) {
        b.mode = M_WALK; b.blend = 0; b.idle_n = 0; b.vx = b.wz = 0; memset(&b.ws, 0, sizeof b.ws);
        b.pose = POSE_STAND; memcpy(b.from, b.q, sizeof b.q);
      }
#endif
      break;
    case M_WALK: break;
  }

#if HAS_WALK
  if (b.mode == M_WALK) {
    b.vx = toward(b.vx, go ? b.cmd_vx : 0, WALK_VREF * TICK / RAMP_S);
    b.wz = toward(b.wz, go ? b.cmd_wz : 0, 1.f * TICK / RAMP_S);
    bool turning = b.wz != 0 || (go && b.cmd_wz != 0);
    if (turning) b.ws.heading = 0;           // after a turn, hold the new heading, not the old one
    float t[WALK_J];
    walk_step(&b.ws, b.g, b.w, b.vx, turning ? b.wz : b.vx != 0 ? NAN : 0, t);
    b.blend = clampf(b.blend + TICK / BLEND_S, 0, 1);
    for (int j = 0; j < NJ; j++) want[j] = POSE[POSE_STAND][j];
    for (int k = 0; k < WALK_J; k++) want[WALK_MAP[k]] = t[k];
    for (int j = 0; j < NJ; j++) want[j] = b.from[j] + b.blend * (want[j] - b.from[j]);
    rate = JUMP_RATE;
    b.idle_n = (b.vx == 0 && b.wz == 0) ? b.idle_n + 1 : 0;
    if (b.idle_n > 25) b.mode = M_POSE;
  }
#endif

  for (int j = 0; j < NJ; j++) {
    if (!isfinite(want[j])) { b.faults++; continue; }
    b.q[j] = toward(b.q[j], clampf(want[j], JOINT[j].lo, JOINT[j].hi), rate * TICK);
  }
}
