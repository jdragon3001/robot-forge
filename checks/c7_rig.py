"""Plan check C7 for the photo turntable: the scan program, against the angles the CAD wants (forge.families.turntable.camera_poses).

  python checks/c7_rig.py            the scan code on this computer, a few seconds
  python checks/c7_rig.py chip       the compiled binary in Espressif's QEMU (build it first: python -m forge.firmware rig)

The program under test gets time and "phone connected"; it reports which coils are on, the shutter key and the servo pulse. A model of the motor here turns
coils into angle: it only follows a neighbouring half step, as a real rotor does. Exit code 0 = all ok."""
import math, subprocess, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parent.parent; sys.path.insert(0, str(ROOT))
from forge import rig_firmware as rf
from forge.assembly import load
from forge.families.turntable import camera_poses

SEQ = [1, 3, 2, 6, 4, 12, 8, 9]      # which half step a coil pattern holds the rotor at, IN1 = bit 0
GEAR = (22 * 26 * 31 * 32) / (9 * 9 * 10 * 11) * 64; TMP = ROOT / ".tmp/firmware"
IDLE, STILL, PRESS, LOST = 0, 6, 7, 10


class Native:
    def __init__(s, d):
        TMP.mkdir(parents=True, exist_ok=True); exe = TMP / ("rig_" + str(d).replace(str(ROOT), "").replace("/", "_").replace(" ", "_")); subprocess.run(["clang++", "-std=c++17", "-O1", "-I", str(d), str(rf.SRC / "native.cpp"), "-o", str(exe)], check=True)
        s.p = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    def send(s, l): s.p.stdin.write(l + "\n"); s.p.stdin.flush()
    def line(s): return s.p.stdout.readline().strip()
    def close(s): s.p.kill(); s.p.wait()


class Rig:
    """The machine round the program: rotor, arm, key."""
    def __init__(s, dev, m):
        s.d, s.m = dev, m; s.rotor = 0; s.at = None; s.t = 0; s.coil = s.key = s.phase = s.servo = 0; s.us = None; s.shots = []; s.slips = 0; s.log = []; s.back = 0; s.far = 0
    def cmd(s, c): s.d.send(c); return s.d.line()
    def run(s, ms, phone=1):
        while ms > 0:
            n = min(ms, 4000); ms -= n; s.d.send(f"T {n} {phone}")
            while True:
                l = s.d.line().split()
                if not l: raise RuntimeError("the program stopped answering")
                if l[0] == "t": s.t = int(l[1]); s.photo = int(l[3]); break
                t, coil, key, ph, servo, us = int(l[1]), *map(int, l[2:6]), float(l[6])
                if coil:
                    k = SEQ.index(coil); d = 0 if s.at is None else (k - s.at + 4) % 8 - 4
                    if abs(d) > 1: s.slips += 1
                    s.at = k; s.rotor += d; s.far = max(s.far, s.rotor); s.back = max(s.back, s.far - s.rotor)
                    if d: s.moved = t
                if key and not s.key: s.shots.append((t, s.rotor, us, t - max(getattr(s, "moved", 0), getattr(s, "armed", 0))))
                if us != s.us: s.armed = t
                s.log.append((t, s.rotor, us, coil, ph)); s.coil, s.key, s.phase, s.servo, s.us = coil, key, ph, servo, us
    def until_idle(s, first=8000):
        s.run(first)
        while s.phase != IDLE: s.run(1000)
    def plate(s, steps): return steps * 360 / GEAR
    def height(s, us, sign=-1):                          # CAD side: longer pulse turns the shaft counter-clockwise, the gears turn it round and divide
        g = s.m.meta["gears"]; return s.m.meta["rig"]["mid"] + sign * ((us - 500) / 2000 * 180 - 90) / g["ratio"]


def scan(r, per, fails, timer=False):
    m = r.m; want = camera_poses(m, per=per); h = m.meta["rig"]["heights"]
    def ok(c, t, quiet=False):
        if not c: fails.append(t)
        if not quiet or not c: print("  ok  " if c else "  FAIL", t, flush=True)
    r.shots.clear(); r.log.clear(); r.far, r.back = r.rotor, 0; ok(r.cmd(f"per {per}") == "ok", f"{per} photos in a turn is accepted", True); ok(r.cmd("timer 5" if timer else "start") == "ok", "it starts", True)
    t0 = r.t; n = 0
    r.run(9000); ok(r.coil == 0 and r.servo == 0, "nothing moves for the first 9 seconds", True)
    while r.phase != IDLE or n == 0:
        r.run(4000); n += 1
        if n > 400: ok(False, "the scan ends"); return
    a0 = next(x for x in r.log if x[4] == 5)[1]                                   # rotor when the first photo's turn begins = the start of the scan
    if timer: cue = next(x[0] for x in r.log if x[4] == 5); got = []
    if not timer:
        ok(len(r.shots) == per * h, f"{len(r.shots)} shutter presses for {h} heights x {per}")
        q = [(math.degrees(a["turn"]), m.meta["rig"]["mid"] + math.degrees(a["arm"])) for a, _, _ in want]; shots = r.shots[:len(q)]
        et = max(abs((r.plate(s[1] - a0) - a[0] + 180) % 360 - 180) for s, a in zip(shots, q)); ea = max(abs(r.height(s[2]) - a[1]) for s, a in zip(shots, q))
        ok(et <= 360 / GEAR, f"each photo at the plate angle of the CAD: worst {et:.3f} deg (one step is {360 / GEAR:.3f})"); ok(ea < .2, f"and at its height: worst {ea:.2f} deg")
        ok(min(s[3] for s in shots) >= 1000, f"plate and arm have stood still for {min(s[3] for s in shots)} ms or more before each photo")
    end = r.rotor - a0; ok(abs(end - h * GEAR) <= 1, f"back at the start after {h} turns: {end} steps, {end - h * GEAR:+.2f} from {h} true turns")
    ok(r.slips == 0 and r.back <= 97, f"the rotor could follow every step ({r.slips} jumps), and it went back only to take up play")
    ok(r.coil == 0, "coils off at the end"); r.run(3000); ok(r.servo == 0, "servo rests with the arm at its lowest")
    s = (r.log[-1][0] - t0) / 1000; print(f"       one scan takes {s / 60:.1f} minutes")
    if timer:
        log = np.array([(x[0], x[1], x[2]) for x in r.log]); chg = np.r_[True, (np.diff(log[:, 1]) != 0) | (np.diff(log[:, 2]) != 0)]; tm, ro = log[chg, 0], log[chg, 1]
        for first in (0, 1):                                                       # cameras that shoot at once, and those that wait one interval
            for late in (100, 700, 1300):                                          # how fast the owner starts the camera's timer
                shot = np.arange(cue + 300 + late * 0 + first * 5000, tm[-1] + 1, 5000) + late - 300; i = np.searchsorted(tm, shot) - 1; calm = shot - tm[np.maximum(i, 0)] >= 1000
                calm |= shot < cue + 600; seen = {round(r.plate(ro[max(k, 0)] - a0), 1) for k, c in zip(i, calm) if c}; got.append(len(seen))
        ok(min(got) >= per * h, f"a camera on its own 5 s timer catches every place, whenever it was started: {got} different places, {per * h} needed")


def checks(r, fails):
    def ok(c, t):
        if not c: fails.append(t)
        print("  ok  " if c else "  FAIL", t, flush=True)
    ok("arm test" in r.cmd("start"), "refuses to scan before the owner has seen the arm rise once")
    ok(r.cmd("test") == "ok", "arm test starts"); r.until_idle(); hs = [r.height(x[2]) for x in r.log if x[4] >= 12]; us = [x[2] for x in r.log if x[4] == 13]
    ok(max(us) - min(us) < 230 and abs(max(hs) - r.m.meta["rig"]["mid"] - 6) < .3, f"from the middle it rises {max(hs) - r.m.meta['rig']['mid']:.1f} deg, no more")
    r.cmd("sank"); r.cmd("test"); n = len(r.log); r.until_idle(); hs = [r.height(x[2]) for x in r.log[n:] if x[4] == 13]; ok(min(hs) < r.m.meta["rig"]["mid"] - 5.7, "'No, it sank' turns the direction round"); r.cmd("sank")
    r.cmd("rose"); r.run(100, 0); ok("pair" in r.cmd("start"), "refuses to start without a phone")
    ok(r.cmd("photo") != "click", "and has no shutter then"); r.run(50, 1); n = len(r.shots); ok(r.cmd("photo") == "click", "test button presses the shutter"); r.run(300); ok(len(r.shots) == n + 1 and not r.key, "once, and lets go")
    # the first step only tells the model where its rotor stands
    a = r.rotor; ok(r.cmd("plate") == "ok", "the plate test starts"); r.until_idle(6000); ok(r.rotor - a in (1018, 1019) and r.coil == 0 and r.slips == 0, f"it turns a quarter, {r.plate(r.rotor - a):.1f} deg, and lets go ({r.rotor - a} half steps, coils {r.coil}, slips {r.slips})")
    # stop at any moment: 25 places spread over a scan, each must be dead within one tick
    bad = 0; seen = set(); rng = np.random.default_rng(3)
    for k in range(25):
        r.cmd("start"); r.run(int(10000 + rng.uniform(0, 22000))); seen.add(r.phase); r.cmd("stop"); r.run(1); a = (r.rotor, r.us); r.run(5000)
        bad += (r.rotor, r.us) != a or r.coil != 0 or r.key != 0 or r.phase != IDLE or r.servo != 1
        if k % 8 == 0: r.run(26000); bad += r.servo != 0
    ok(bad == 0, f"stop works at any moment: 25 tries in {len(seen)} different phases; coils off at once, arm held 30 s, then let go")
    # the phone drops out in the middle
    r.shots.clear(); r.cmd("per 13"); r.cmd("start"); r.run(30000); r.run(60000, 0); a = len(r.shots); lost = r.phase; ok(lost == LOST and r.coil == 0, "phone gone: the scan waits, coils off")
    n = 0
    while r.phase != IDLE and n < 200: r.run(4000); n += 1
    ok(len(r.shots) in (39, 40), f"phone back: it goes on and still makes all 39 ({len(r.shots)} presses)")


def test(make, m, d):
    fails = []; dev = make(d); r = Rig(dev, m)
    try: checks(r, fails); scan(r, 24, fails); scan(r, 13, fails); scan(r, 13, fails, timer=True)
    finally: dev.close()
    return fails


def pins(m, out):
    """The first turn again, reading what the binary writes into the chip's own output registers: right pins, right order."""
    import re
    from forge import hil
    want = rf.numbers(m)["pins"]; t = TMP / "rig-trace.log"; t.unlink(missing_ok=True); TMP.mkdir(parents=True, exist_ok=True); d = hil.RigLink(out / "rig", t); r = Rig(d, m)
    try: r.cmd("rose"); r.run(10); r.cmd("start"); r.run(10900); r.cmd("stop"); r.run(5)
    finally: d.close()
    told = [x[3] for i, x in enumerate(r.log) if i == 0 or x[3] != r.log[i - 1][3]]; now, got, n = 0, [], 0
    for l in open(t, errors="replace"):
        a = re.search(r"memory_region_ops_write .*?addr 0x6000400([8c]) value 0x([0-9a-f]+)", l)
        if a and int(a[2], 16) in [1 << p for p in want]:
            k = want.index(int(a[2], 16).bit_length() - 1); now = now | 1 << k if a[1] == "8" else now & ~(1 << k); n += 1
            if n % 4 == 0 and (not got or got[-1] != now): got.append(now)         # four pins are written for every change
    t.unlink(); good = len(told) > 100 and got == told
    print("  ok  " if good else "  FAIL", f"the chip's output registers: pins {want} fire as IN1..IN4 in the reported order, {len(got)} changes"); return [] if good else [f"output registers: {got[:12]} for {told[:12]}"]


def fault(make, m, name, what, d):
    print(f"planted fault: {name}"); fails = []; dev = make(d); r = Rig(dev, m)
    try: r.cmd("rose"); r.run(10); scan(r, 24, fails)
    finally: dev.close()
    print(f"  {'ok   caught' if fails else 'FAIL not caught'}: {name}"); return [] if fails else [name]


if __name__ == "__main__":
    m = load("rig"); chip = "chip" in sys.argv; out = ROOT / "machines/rig/build/firmware"
    if chip:
        from forge import hil
        f = test(lambda d: hil.RigLink(d), m, out / "rig") + pins(m, out)
    else:
        f = test(Native, m, rf.generate(m, out))
        n = rf.numbers(m); a, b = n["rev"]
        for name, ch in (("motor gear ratio 64:1 instead of 63.68:1", dict(rev=(4096, 1))), ("lift gear 2:1 instead of 3:1", dict(ratio=2)), ("lift direction the wrong way round", dict(sign=-n["sign"]))):
            f += fault(Native, m, name, ch, rf.generate(m, TMP / "rigbad" / name.split()[0] / str(len(name)), **ch))
    print(f"C7 rig ({'esp32s3 binary in QEMU' if chip else 'native'}):", "ok" if not f else "FAIL " + "; ".join(f)); sys.exit(bool(f))
