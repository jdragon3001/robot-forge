// Text commands, one per line, the same on USB, on the UART pins and in the Mac build.
//   I ax ay az gx gy gz vbat     hardware-in-the-loop: one 20 ms tick from these readings (m/s2, rad/s, V)
//     -> P <mode> <pulse of each joint in half microseconds, 0 = off>
//   go <vx m/s> <wz rad/s> [s]   stop   pose <name>   trim <joint> <deg>   on   off   status
// save, wifi, reboot and hil live in robot.ino, because they need the chip.
#pragma once
#include <stdio.h>
#include <stdlib.h>
#include "brain.h"

static uint16_t pulse_half_us(const Brain &b, int j) { return b.on[j] ? (uint16_t)lroundf(2 * joint_pulse_us(j, b.q[j], b.trim[j])) : 0; }
static int find_joint(const char *s) { for (int j = 0; j < NJ; j++) if (!strcmp(s, JOINT[j].name)) return j; return -1; }
static int find_pose(const char *s) { for (int p = 0; p < N_POSES; p++) if (!strcmp(s, POSE_NAME[p])) return p; return -1; }

// Returns false when the line is not one of ours. ticked: the brain moved, so the pulses must be written.
static bool shell_line(Brain &b, const char *line, char *out, size_t n, bool allow_hil, bool &ticked) {
  char cmd[12] = "", name[24] = ""; float x = 0, y = 0, z = 0; ticked = false;
  if (line[0] == 'I' && line[1] == ' ') {
    if (!allow_hil) { snprintf(out, n, "ERR send hil first"); return true; }
    float v[7]; const char *p = line + 1; char *e;
    for (int i = 0; i < 7; i++) { v[i] = strtof(p, &e); if (e == p) { snprintf(out, n, "ERR I needs 7 numbers"); return true; } p = e; }
    Sense s = {{v[0], v[1], v[2]}, {v[3], v[4], v[5]}, v[6], true};
    brain_tick(b, s); ticked = true;
    size_t k = snprintf(out, n, "P %d", b.mode);
    for (int j = 0; j < NJ && k < n; j++) k += snprintf(out + k, n - k, " %u", pulse_half_us(b, j));
    return true;
  }
  sscanf(line, "%11s", cmd);
  if (!strcmp(cmd, "go")) {
    int c = sscanf(line, "%*s %f %f %f", &x, &y, &z); if (c < 3) z = 1;
    if (!isfinite(x) || !isfinite(y) || !isfinite(z)) x = y = z = 0;
    brain_drive(b, x, y, clampf(z, 0, 10)); snprintf(out, n, "ok");
  } else if (!strcmp(cmd, "stop")) { brain_drive(b, 0, 0, 0); snprintf(out, n, "ok"); }
  else if (!strcmp(cmd, "pose")) {
    sscanf(line, "%*s %23s", name); int p = find_pose(name);
    if (p >= 0) { brain_pose(b, p); snprintf(out, n, "ok"); }
    else { size_t k = snprintf(out, n, "ERR poses:"); for (int i = 0; i < N_POSES && k < n; i++) k += snprintf(out + k, n - k, " %s", POSE_NAME[i]); }
  } else if (!strcmp(cmd, "trim")) {
    int c = sscanf(line, "%*s %23s %f", name, &x), j = find_joint(name);
    if (c == 2 && j >= 0 && isfinite(x)) b.trim[j] = clampf(x, -TRIM_MAX, TRIM_MAX);
    size_t k = snprintf(out, n, c == 2 && j < 0 ? "ERR joints:" : "trim");
    for (int i = 0; i < NJ && k < n; i++) k += snprintf(out + k, n - k, " %s=%.1f", JOINT[i].name, b.trim[i]);
  } else if (!strcmp(cmd, "on")) { brain_start(b); snprintf(out, n, "ok"); }
  else if (!strcmp(cmd, "off")) { brain_off(b, M_OFF); snprintf(out, n, "ok"); }
  else if (!strcmp(cmd, "status"))
    snprintf(out, n, "%s mode=%s vbat=%.2f grav=%.3f,%.3f,%.3f gyro=%.3f,%.3f,%.3f faults=%u", ROBOT_NAME, MODE_NAME[b.mode], b.vbat,
             b.g[0], b.g[1], b.g[2], b.w[0], b.w[1], b.w[2], (unsigned)b.faults);
  else return false;
  return true;
}
