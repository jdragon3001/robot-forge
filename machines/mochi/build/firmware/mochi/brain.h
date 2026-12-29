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
static const float LOOK_RATE = 2.0f;         // rad/s, a body that stays put, following the pad
static const float LIFE_RATE = 0.7f;         // rad/s, the fastest moment of a look of its own
static const float LIGHT_S = 1.5f;           // s, the light from off to full
static const int EMPTY_TICKS = 1500;         // 30 s from a flat battery to switching itself off
static const int NOBATT_TICKS = 30000;       // 10 min without a reading, and no computer on the USB: the same, because the battery may be draining unseen
static const int EDGE_AWAY = 40;             // ticks it goes on backing away after the desk is under every sensor again
static const float SAG_S = 0.6f;             // s of a sagging battery before a blocked robot lets go
static const int START_GAP = 8;             // ticks between switching on one servo and the next

enum Mode : uint8_t { M_OFF, M_START, M_POSE, M_WALK, M_LOWBATT, M_FALLEN, M_NOBATT, M_SLEEP, M_BLOCKED };   // NOBATT: the battery cannot be read. SLEEP: the last act, only a reset ends it. BLOCKED: the motors pulled the battery down for too long
static const char *const MODE_NAME[] = {"off", "start", "pose", "walk", "lowbatt", "fallen", "nobatt", "asleep", "blocked"};

struct Sense { float acc[3], gyro[3]; float vbat; bool imu; uint8_t edge; };   // IMU chip axes; m/s2, rad/s, V; edge: bit 0 front left, 1 front right, 2 rear left, 3 rear right, set = no desk there

struct Brain {
  Mode mode = M_OFF;
  float q[NJ] = {}, trim[NJ] = {};          // commanded angle (rad); trim (servo degrees)
  bool on[NJ] = {};
  float g[3] = {0, 0, -1}, w[3] = {}, bias[3] = {};   // unit gravity and turn rate, body axes
  bool g_known = false;
  int pose = POSE_STAND, n = 0, tilt_n = 0, drop_n = 0, calm_n = 0, low_n = 0, idle_n = 0;
  float cmd_vx = 0, cmd_wz = 0, vx = 0, wz = 0; int cmd_left = 0;
  int bad_n = 0, good_n = 0, empty_n = 0; bool usb = false;                    // bad_n: ticks without a believable battery reading; usb: a computer is on the cable
  float vbat = 0, blend = 1, from[NJ] = {};
  uint32_t faults = 0;
  int edge_n[4] = {}, away = 0, spin = 0, away_n = 0;    // ticks each sensor has seen no desk; the way back to the desk: -1 backwards, 1 forwards
  float v_rest = 0; int sag_n = 0;             // battery volts when nothing is blocked
  int wig = -1, wig_n = 0;                     // the joint that waves, to show that its lead is in the right socket
  bool life = true, look = false;           // life: looks around by itself. look: the pad has it
  float aim[NJ] = {}, l_from[2] = {}, l_to[2] = {}; int rest = 150, l_n = 0, l_len = 0;   // rest: ticks until it comes to life, -1 = never
  uint32_t looks = 0, rng = 2463534242u;    // looks: how many it has started; the eyes blink with each
  bool light = LED_N > 0; float light_set = .6f, light_now = 0;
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
static void brain_wiggle(Brain &b, int j) { b.wig = j; b.wig_n = 100; b.cmd_left = 0; if (b.mode == M_WALK) b.mode = M_POSE; }
static void brain_pose(Brain &b, int p) {
  b.pose = p; b.cmd_vx = b.cmd_wz = 0; b.cmd_left = 0;
  if (b.mode == M_WALK) b.mode = M_POSE;
#if FIXED_BASE                               // Centre and sleep last until Wake; any other pose for 8 s
  b.look = false; b.l_len = 0; memcpy(b.aim, POSE[p], sizeof b.aim); b.rest = p == POSE_ZERO || !strcmp(POSE_NAME[p], "sleep") ? -1 : 400;
#endif
}
#if FIXED_BASE
static const int LJ[2] = {J_PAN, J_TILT};
static void brain_look(Brain &b, float pan, float tilt, float hold_s) {   // -1..1 of the joints' own range, 0 = straight ahead
  float v[2] = {clampf(pan, -1, 1), clampf(tilt, -1, 1)};
  if (b.rest < 0) memcpy(b.aim, b.q, sizeof b.aim);
  for (int k = 0; k < 2; k++) b.aim[LJ[k]] = v[k] * (v[k] > 0 ? JOINT[LJ[k]].hi : -JOINT[LJ[k]].lo);
  b.look = true; b.l_len = 0; b.cmd_left = (int)(hold_s / TICK); b.rest = 200;
}
static float brain_rand(Brain &b) { b.rng ^= b.rng << 13; b.rng ^= b.rng >> 17; b.rng ^= b.rng << 5; return (b.rng >> 8) / 16777216.f; }
static void life_look(Brain &b) {            // choose the next thing to look at: often only a small tilt of the head
  bool small = brain_rand(b) < .35f; float far = 0;
  for (int k = 0; k < 2; k++) {
    const JointCfg &c = JOINT[LJ[k]]; float q = b.q[LJ[k]], r = brain_rand(b) + brain_rand(b) - 1;     // r: -1..1, the middle most often
    if (!small && !k && r * q > 0 && brain_rand(b) < .7f) r = -r;          // not for ever on one side
    float to = small ? q + r * (k ? .2f : .1f) : r * .8f * (r > 0 ? c.hi : -c.lo);
    b.l_from[k] = q; b.l_to[k] = clampf(to, c.lo * .8f, c.hi * .8f); far = fmaxf(far, fabsf(b.l_to[k] - q));
  }
  float s = 1.875f * far / LIFE_RATE; b.l_len = (int)((s < .6f ? .6f : s) / TICK); b.l_n = 0; b.looks++;
  b.rest = 40 + (int)(150 * brain_rand(b));   // then stay 0.8 to 3.8 s
}
#endif
static void brain_start(Brain &b) {          // wake up standing, one servo after another
  b.mode = M_START; b.n = 0; b.empty_n = 0; b.pose = POSE_STAND; b.vx = b.wz = 0; b.sag_n = b.away_n = 0; b.v_rest = 0; b.wig = -1;
  for (int j = 0; j < NJ; j++) { b.on[j] = false; b.q[j] = b.aim[j] = POSE[POSE_STAND][j]; }
  b.look = false; b.l_len = 0; b.rest = 150;
}
static bool brain_empty(const Brain &b) { return b.mode == M_LOWBATT || b.mode == M_NOBATT || b.mode == M_SLEEP; }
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

static uint8_t light_level(const Brain &b) { return (uint8_t)lroundf(LED_MAX * powf(b.light_now, 2.2f)); }   // eyes see small steps in the dark best

static void brain_tick(Brain &b, const Sense &s) {
  if (b.mode == M_SLEEP) return;
  brain_feel(b, s);
  b.light_now = toward(b.light_now, b.light ? b.light_set : 0, TICK / LIGHT_S);

  // things that stop the robot, most urgent first
  b.tilt_n = b.g[2] > -TILT_COS ? b.tilt_n + 1 : 0;
  if (b.tilt_n >= 10 || b.drop_n >= 4) { if (brain_empty(b)) for (int j = 0; j < NJ; j++) b.on[j] = false; else if (b.mode != M_OFF && b.mode != M_FALLEN) brain_off(b, M_FALLEN); }
#if PIN_VBAT >= 0
  if (s.vbat > VBAT_NONE && s.vbat < VBAT_HIGH) {
    b.vbat = b.vbat < 1 || b.bad_n ? s.vbat : b.vbat + (s.vbat - b.vbat) * TICK; b.bad_n = 0; b.good_n++;
    b.low_n = b.vbat < VBAT_LOW ? b.low_n + 1 : 0;
    if (b.low_n >= 150 && b.mode != M_LOWBATT) { b.mode = M_LOWBATT; b.n = b.empty_n = 0; }                  // in every mode: also lying down or switched off it would drain
  } else {                                   // nothing there, or more than any 2S pack has: a broken wire. Without the reading nothing protects the battery
    b.bad_n++; b.good_n = 0;
    if (b.bad_n >= 25 && !brain_empty(b)) { b.mode = M_NOBATT; b.n = b.empty_n = 0; }
  }
  if (SAG_V > 0 && !b.bad_n && !brain_empty(b) && b.mode != M_OFF && b.mode != M_BLOCKED) {      // no servo reports its current, but all of them blocked pull the battery down
    bool sag = b.v_rest > 1 && s.vbat < b.v_rest - SAG_V;
    b.sag_n = sag ? b.sag_n + 1 : b.sag_n > 0 ? b.sag_n - 1 : 0;
    if (!sag) b.v_rest = b.v_rest < 1 ? s.vbat : b.v_rest + (s.vbat - b.v_rest) * TICK / 5;
    if (b.sag_n > SAG_S / TICK) brain_off(b, M_BLOCKED);
  }
  if (b.mode == M_LOWBATT || (b.mode == M_NOBATT && !b.usb)) b.empty_n++;
  if (b.empty_n >= (b.mode == M_LOWBATT ? EMPTY_TICKS : NOBATT_TICKS)) { brain_off(b, M_SLEEP); return; }
#endif

  float want[NJ], rate = POSE_RATE;
  for (int j = 0; j < NJ; j++) want[j] = b.q[j];
  bool go = HAS_WALK && b.cmd_left > 0 && (b.cmd_vx != 0 || b.cmd_wz != 0);
  if (b.cmd_left > 0) b.cmd_left--; else go = false;
  float cvx = b.cmd_vx, cwz = b.cmd_wz, hurry = 1;
#if N_EDGE
  int seen = 0;
  for (int i = 0; i < 4; i++) { b.edge_n[i] = s.edge >> i & 1 ? b.edge_n[i] + 1 : 0; seen |= (b.edge_n[i] >= 2) << i; }
  bool f = seen & 3, r = seen & 12; int side = (seen & 5 ? 1 : 0) - (seen & 10 ? 1 : 0);      // 1: only on the left
  if (f && r) { go = false; b.away_n = 0; }    // held in a hand, or a desk too black to see: stand still
  else if (b.mode == M_WALK || go) {
    if (f || r) { b.away = f ? -1 : 1; b.spin = f ? -side : side; b.away_n = EDGE_AWAY; }
    if (b.away_n > 0) {                        // square to the edge: straight back. At an angle: turn on the spot until the desk is ahead again
      b.away_n--; go = true;
      if (cvx * b.away <= 0 || cwz) { cvx = b.spin ? 0 : b.away * VX_MAX; cwz = b.spin * WZ_MAX; hurry = 3; }
    }
  }
#endif
  (void)go; (void)cvx; (void)cwz; (void)hurry;                                  // a body that cannot walk has no use for it

  switch (b.mode) {
    case M_OFF: case M_SLEEP: case M_BLOCKED: return;
    case M_FALLEN: {
      bool calm = b.g[2] < -.9f && b.drop_n == 0 && fabsf(b.w[0]) + fabsf(b.w[1]) + fabsf(b.w[2]) < .3f;
      if ((b.calm_n = calm ? b.calm_n + 1 : 0) >= 100) brain_start(b);   // set down, level and still for 2 s
      return;
    }
    case M_START:
      if (!b.n && (b.low_n || b.bad_n)) return;       // no servo gets power before the battery is known to be good
      if (b.n % START_GAP == 0 && b.n / START_GAP < NJ) b.on[b.n / START_GAP] = true;
      if (++b.n > (NJ - 1) * START_GAP + 25) b.mode = M_POSE;
      return;
    case M_LOWBATT: case M_NOBATT: {         // sit, then let go. Only a charged battery or a restart ends this.
      bool there = true; rate = SIT_RATE;
      for (int j = 0; j < NJ; j++) { want[j] = POSE[POSE_SIT][j]; there &= fabsf(b.q[j] - want[j]) < .01f; }
      if (there && ++b.n > 50) for (int j = 0; j < NJ; j++) b.on[j] = false;
      if (b.mode == M_NOBATT) { if (b.good_n >= 50) { brain_off(b, M_OFF); return; } }      // read again, but a wire that comes and goes must not make it stand up: "Wake" does
      else if (b.vbat > VBAT_LOW + VBAT_BACK && !b.bad_n) { brain_start(b); return; }
      break;
    }
    case M_POSE:
      for (int j = 0; j < NJ; j++) want[j] = POSE[b.pose][j];
      if (b.wig >= 0) { want[b.wig] += .17f * sinf(b.wig_n * .1885f); if (--b.wig_n <= 0) b.wig = -1; }        // three waves of 10 degrees in 2 s
#if FIXED_BASE
      if (b.look && b.cmd_left <= 0) b.look = false;
      if (b.l_len) {                         // on its way: smooth start, smooth stop
        float u = (float)++b.l_n / b.l_len, e = u * u * u * (10 + u * (6 * u - 15)); if (b.l_n >= b.l_len) b.l_len = 0;
        for (int k = 0; k < 2; k++) b.aim[LJ[k]] = b.l_from[k] + e * (b.l_to[k] - b.l_from[k]);
        for (int j = 0; j < NJ; j++) want[j] = b.aim[j];
      } else {
        if (b.rest > 0 && !b.look) b.rest--;
        if (b.rest == 0 && b.life) life_look(b);
        rate = LOOK_RATE;
        for (int j = 0; j < NJ; j++) { float d = b.aim[j] - b.q[j]; want[j] = fabsf(d) < .002f ? b.aim[j] : b.q[j] + .2f * d; }
      }
#endif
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
    b.vx = toward(b.vx, go ? cvx : 0, hurry * WALK_VREF * TICK / RAMP_S);
    b.wz = toward(b.wz, go ? cwz : 0, hurry * TICK / RAMP_S);
    bool turning = b.wz != 0 || (go && cwz != 0);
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
