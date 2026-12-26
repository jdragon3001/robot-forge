"""Hardware in the loop: the compiled firmware drives the simulated robot, one 20 ms tick at a time.

The firmware (in Espressif's QEMU, on a real board, or built for this computer) gets the simulated IMU as text over its serial port and
answers with servo pulses. Pulses are turned into angles by the CAD's own numbers, never by config.h, and move MuJoCo."""
from __future__ import annotations
import math, os, re, select, shutil, subprocess, sys, time
from pathlib import Path
import numpy as np
from . import firmware as fw, tools, train
from .assembly import ROOT

QEMU_TAG, QEMU_VER = "esp-develop-9.2.2-20261109", "esp_develop_9.2.2_20261109"
MODES = "off start pose walk lowbatt fallen nobatt asleep blocked".split()
G0 = 9.81


def qemu_bin():
    """Espressif's own QEMU build; Homebrew's and Ubuntu's have no ESP32 machine. Fetched once (4 MB) when it is not on this computer."""
    if tools.find("qemu-esp"): return tools.find("qemu-esp")
    import platform, urllib.request
    cpu = {"arm64": "aarch64"}.get(platform.machine(), platform.machine()); osn = {"Darwin": "apple-darwin", "Linux": "linux-gnu"}[platform.system()]
    d = ROOT / "firmware" / ".arduino" / "qemu" / QEMU_VER / f"{cpu}-{osn}"; b = d / "qemu" / "bin" / "qemu-system-xtensa"      # one folder per platform
    if not b.exists():
        f = f"qemu-xtensa-softmmu-{QEMU_VER}-{cpu}-{osn}.tar.xz"; d.mkdir(parents=True, exist_ok=True)
        urllib.request.urlretrieve(f"https://github.com/espressif/qemu/releases/download/{QEMU_TAG}/{f}", d / f)
        subprocess.run(["tar", "xf", str(d / f), "-C", str(d)], check=True)
    return str(b)


class Link:
    """Line protocol to a firmware, whatever runs it."""
    READY = " mode="                                      # what its answer to "status" looks like
    def __init__(self, cmd, boots=False):
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=0); self.buf = b""; self.log = []
        os.set_blocking(self.p.stdout.fileno(), False); self.boots = boots
        if boots:
            try: self.handshake()
            except BaseException: self.close(); raise

    def line(self, timeout):
        end = time.time() + timeout
        while b"\n" not in self.buf:
            left = end - time.time()
            if left <= 0: return None
            if self.p.poll() is not None: raise RuntimeError("the emulator stopped:\n" + "\n".join(self.log[-25:]))
            if select.select([self.p.stdout], [], [], left)[0]: self.buf += self.p.stdout.read(65536) or b""
        l, self.buf = self.buf.split(b"\n", 1); l = l.decode("latin1").strip(); self.log.append(l); return l

    def send(self, s):
        assert len(s) < 120, "the emulated serial port loses lines longer than its 128-byte buffer"
        self.p.stdin.write((s + "\n").encode())

    def ask(self, s, want=lambda l: True, timeout=60):
        self.send(s); end = time.time() + timeout
        while time.time() < end:
            l = self.line(end - time.time())
            if l and "Guru Meditation" in l: raise RuntimeError("the firmware crashed:\n" + "\n".join(self.log[-25:]))
            if l and want(l): return l
        raise TimeoutError(f"no answer to {s!r}:\n" + "\n".join(self.log[-25:]))

    def handshake(self, timeout=90):
        end = time.time() + timeout
        while time.time() < end:
            self.send("hil"); l = self.line(.1)           # it listens for half a second after a reset, so keep asking
            while l is not None:
                if l.startswith("HIL ready"): break
                l = self.line(.1)
            if l: break
        else: raise TimeoutError("the firmware never got ready:\n" + "\n".join(self.log[-40:]))
        while time.time() < end + timeout:                # let it answer every waiting "hil"; a line sent into a full buffer is lost, so ask again
            while self.line(1) is not None: pass
            self.send("status"); l = self.line(8)
            while l is not None:
                if self.READY in l: return
                l = self.line(2)
        raise TimeoutError("the firmware does not answer 'status':\n" + "\n".join(self.log[-25:]))

    def tick(self, acc, gyro, vbat, edge=0):
        r = self.ask("I " + " ".join(f"{v:.4f}" for v in (*acc, *gyro, vbat)) + (f" {edge}" if edge else ""), lambda l: l.startswith("P ")).split()
        return MODES[int(r[1])], np.array(r[2:], int) / 2          # microseconds, 0 = off

    def close(self):
        if self.p.poll() is None: self.p.terminate(); self.p.wait(5)


def qemu(merged_bin, chip, flash, extra=(), link=None):
    """flash: a scratch copy of the image; the emulated chip writes its saved trims into it."""
    link = link or Link; shutil.copy(merged_bin, flash); fuse = []
    if chip == "esp32s3":      # say "ADC calibrated at the factory", as every sold chip does (eFuse block 2, bit 128); without it ESP-IDF calibrates at boot and waits for ever for an ADC the emulator does not have
        f = Path(flash).with_suffix(".efuse"); b = bytearray(1024); b[64] = 1; f.write_bytes(b)
        fuse = ["-drive", f"file={f},if=none,format=raw,id=efuse", "-global", "driver=nvram.esp32s3.efuse,property=drive,value=efuse"]
    return link([qemu_bin(), "-M", chip, "-display", "none", "-monitor", "none", "-serial", "stdio", "-drive", f"file={flash},if=mtd,format=raw", *fuse, *extra], boots=True)


class RigLink:
    """The photo turntable's compiled program in QEMU, for checks/c7_rig.py. trace: a file for the log of every register write."""
    def __init__(self, sketch, trace=None):
        d = Path(sketch).parent; b = next((d / "bin-esp32s3").glob("*.merged.bin")); extra = ["-trace", "memory_region_ops_write", "-D", str(trace)] if trace else []
        class L(Link): READY = "|"
        self.l = qemu(b, "esp32s3", d / "flash-rig.bin", extra, L)
    def send(self, s): self.l.send(s)
    def line(self):
        l = self.l.line(120)
        if l is None or "Guru Meditation" in l: raise RuntimeError("no answer from the chip:\n" + "\n".join(self.l.log[-25:]))
        return l
    def close(self): self.l.close()


def pwm_registers(trace, n):
    """What the binary's PWM driver really wrote into the ESP32-S3's MCPWM and GPIO matrix registers, from QEMU's log of every register write.
    Returns (pins, frames): the GPIO each of n outputs is routed to, and the pulse widths (us) after each tick's writes, 0 = held low."""
    PWM, GPIO = (0x6001E000, 0x6002C000), 0x60004000; pins, width, forced, frames = {}, [0] * n, [True] * n, []
    for l in open(trace, errors="replace"):
        m = re.search(r"memory_region_ops_write .*?addr 0x([0-9a-f]+) value 0x([0-9a-f]+)", l)
        if not m: continue
        a, v = int(m[1], 16), int(m[2], 16)
        if GPIO + 0x554 <= a < GPIO + 0x554 + 4 * 49 and 160 <= (v & 0x1FF) <= 171: pins[(v & 0x1FF) - 160] = (a - GPIO - 0x554) // 4
        for g, base in enumerate(PWM):
            o = a - base
            for op in range(3):
                for ab in range(2):
                    k = g * 6 + op * 2 + ab
                    if k >= n: continue
                    if o == 0x40 + 0x38 * op + 4 * ab: width[k] = (v & 0xFFFF) / 2; frames.append([0 if f else w for w, f in zip(width, forced)])
                    if o == 0x4C + 0x38 * op and ab == 0:
                        for q in range(2):
                            if k + q < n: forced[k + q] = (v >> (6 + 2 * q)) & 3 == 1      # continuous force mode: 1 = low
    return [pins.get(k) for k in range(n)], frames


def native(sketch, out):
    subprocess.run([shutil.which("clang++") or "g++", "-O1", "-std=c++17", "-Wall", "-Wno-unused-function", f"-I{sketch}", str(ROOT / "firmware/native.cpp"), "-o", str(out)], check=True); return Link([str(out)])


class SimController:
    """The simulation's controller with the state estimate it needs, in float64 numpy: the reference the firmware must match."""
    def __init__(self, ctrl, machine, env):
        self.c, self.env, self.R = ctrl, env, np.array(fw.imu_matrix(machine.meta.get("imu_axes", "+x+y+z")), float)
        self.names = [j.name for j in machine.joints]; self.idx = [self.names.index(n) for n in ctrl.meta["joints"]]; self.stand = np.array([machine.stand.get(n, 0.) for n in self.names])
        self.lim = np.array([[j.lo, j.hi] for j in machine.joints]); self.vmax, self.wmax = ctrl.v_ref, min(1., ctrl.v_ref / env.legs["half_track"])
        self.imu = fw.has_imu(machine); self.g, self.bias, self.walking = None, np.zeros(3), False; self.q = self.stand.copy()

    def feel(self, acc, gyro):
        if not self.imu: self.g, self.w = np.array([0., 0., -1.]), np.zeros(3); return       # a robot without the sensor walks by the clock alone
        a, w = self.R @ acc, self.R @ gyro; n = np.linalg.norm(a)
        if not self.walking and abs(n / G0 - 1) < .05 and (np.abs(w) < .15).all(): self.bias = np.clip(self.bias + (w - self.bias) * .02, -.12, .12)
        self.w = w - self.bias
        if self.g is None: self.g = -a / n
        g = self.g + np.cross(self.g, self.w) * .02
        g = g + .02 / .5 * np.clip(1 - abs(n / G0 - 1) / .4, 0, 1) * (-a / n - g); self.g = g / np.linalg.norm(g)

    def step(self, vx, wz):
        """One tick after feel(). Returns all joint angles."""
        vx, wz = np.clip(vx, -self.vmax, self.vmax), np.clip(wz, -self.wmax, self.wmax); go = vx != 0 or wz != 0
        if go and not self.walking: self.walking, self.phase, self.head, self.last, self.vx, self.wz, self.blend, self.start = True, 0., 0., np.zeros(len(self.idx)), 0., 0., 0., self.q.copy()
        if not self.walking:
            self.q = self.q + np.clip(self.stand - self.q, -.06, .06); return self.q
        self.vx += np.clip(vx - self.vx, -self.c.v_ref * .02 / .3, self.c.v_ref * .02 / .3); self.wz += np.clip(wz - self.wz, -.02 / .3, .02 / .3)
        turning = self.wz != 0 or wz != 0
        if turning: self.head = 0.
        self.head += self.w[2] * .02
        wz_now = self.wz if turning else np.clip(-train.YAW_HOLD * self.head, -1, 1) if self.vx != 0 else 0.
        side = np.array([1., -1., 1., -1.]); gain = np.clip(self.vx / self.c.v_ref - side * wz_now * self.env.legs["half_track"] / self.c.v_ref, -1.4, 1.4)
        ph = 2 * np.pi * self.phase; obs = np.clip(np.r_[self.g, self.w * .2, self.last, np.sin(ph), np.cos(ph), self.vx / self.c.v_ref, wz_now * .5], -10, 10)
        a = self.c.act(obs[None]); t = train.gait_targets(self.c.gait[None], np.array([train.PHASES[self.c.gait_type]], float), np.array([self.phase]), gain[None], self.env.legs, self.env.neutral)[0]
        if a is not None: self.last = a[0]; t = t + train.RESIDUAL * a[0]
        self.phase = (self.phase + self.c.gait[0] * .02) % 1.; self.blend = min(1., self.blend + .02 / .4)
        w = self.stand.copy(); w[self.idx] = np.clip(t, *self.env.lim.T); self.q = np.clip(self.start + self.blend * (w - self.start), *self.lim.T); return self.q


def plan(c, env):
    """(name, seconds, vx, wz, sideways kick m/s)"""
    v, w = c.v_ref, min(1., c.v_ref / env.legs["half_track"])
    return [("stand", .6, 0, 0, 0), ("walk", 6, v, 0, 0), ("turn", 3.5, .7 * v, .7 * w, 0), ("push", 2.5, v, 0, .12)]


def fly(machine, ctrl, link=None, seed=1, trace=None):
    """Walk, turn and take a push. With a link the firmware's pulses move the robot; without, the simulation's own controller does.
    Returns the largest joint disagreement (deg) and what the robot did."""
    env = train.WalkEnvBatch(ctrl.xml, ctrl.meta, 1, 0, randomize=0, gait=ctrl.gait, gait_type=ctrl.gait_type, v_ref=ctrl.v_ref)
    ref = SimController(ctrl, machine, env); rng = np.random.default_rng(seed); bias = rng.uniform(-.02, .02, 3); R = ref.R
    def imu(acc, gyro): r = lambda v: np.round(v, 4); return r(R.T @ (acc + rng.normal(size=3) * .15)), r(R.T @ (gyro + bias + rng.normal(size=3) * .02))
    up = np.array([0, 0, G0]); out = dict(worst_deg=0., worst=None, fell=False, ticks=0); J = machine.joints
    if link:
        first = []                                     # servos come on one at a time, before the robot stands on its feet
        for k in range(400):
            a, w = imu(up, np.zeros(3)); ref.feel(a, w); mode, us = link.tick(a, w, 8.0); first.append(int((us > 0).sum()))
            if mode == "pose": break
        out["one_at_a_time"] = first[0] == 1 and max(np.diff(first)) == 1 and first[-1] == len(J)
    else:
        for k in range(100): ref.feel(*imu(up, np.zeros(3)))
    acc, gyro, err = up, np.zeros(3), []; legs = {}; path = []
    for name, sec, vx, wz, kick in plan(ctrl, env):
        p0, y0 = env.qp[0, env.rq:env.rq + 2].copy(), 0.; yaw = []
        for k in range(round(sec / .02)):
            if kick and k == 50: env.qv[0, env.rv + 1] += kick
            a, w = imu(acc, gyro); ref.feel(a, w); want = ref.step(vx, wz)
            if link:
                if k % 10 == 0: link.ask(f"go {vx:.6f} {wz:.6f} 0.5" if vx or wz else "stop", lambda l: l == "ok")
                mode, us = link.tick(a, w, 8.0)
                q = np.array([fw.pulse_to_q(machine, j, u) for j, u in zip(J, us)]); off = us == 0
                e = np.where(off, 180., np.degrees(np.abs(q - want))); err.append(e)
                if e.max() > out["worst_deg"]: out.update(worst_deg=float(e.max()), worst=(name, k, J[int(e.argmax())].name))
                if mode not in ("pose", "walk"): out["fell"] = f"firmware went to {mode} in {name}"
                q = np.where(off, want, q)
            else: q = want
            v0 = env.qv[0, env.rv:env.rv + 3].copy(); *_, f, i = env.apply(np.clip(q[ref.idx], *env.lim.T)[None])
            x, y, z, s = 0, 0, 0, 0; W, X, Y, Z = env.qp[0, env.rq + 3:env.rq + 7]
            B = np.array([[1 - 2 * (Y * Y + Z * Z), 2 * (X * Y - W * Z), 2 * (X * Z + W * Y)], [2 * (X * Y + W * Z), 1 - 2 * (X * X + Z * Z), 2 * (Y * Z - W * X)], [2 * (X * Z - W * Y), 2 * (Y * Z + W * X), 1 - 2 * (X * X + Y * Y)]])
            acc = B.T @ ((env.qv[0, env.rv:env.rv + 3] - v0) / .02 + up); gyro = env.qv[0, env.rv + 3:env.rv + 6].copy()
            yaw.append(float(i["yaw"][0])); path.append((*env.qp[0, env.rq:env.rq + 3], yaw[-1])); out["ticks"] += 1
            if f[0]: out["fell"] = out["fell"] or f"fell in {name}"
            if out["fell"]: break
        uw = np.unwrap(yaw); legs[name] = dict(dist=float(np.linalg.norm(env.qp[0, env.rq:env.rq + 2] - p0)), turn_deg=float(np.degrees(uw[-1] - uw[0])))
        if out["fell"]: break
    env.close(); out["legs"] = legs; out["path"] = np.array(path); out["rms_deg"] = float(np.sqrt(np.mean(np.square(err)))) if err else 0.; return out
