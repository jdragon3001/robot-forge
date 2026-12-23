"""C7: the compiled ESP32-S3 binary, running in Espressif's QEMU and fed only simulated IMU readings, moves the joints like the
simulation's controller (under 0.5 deg) and walks the MuJoCo robot; and a wrong sign in config.h is caught.

    uv run python checks/c7_firmware.py [machine ...] [--native]

Without names: every machine with a trained walk (or the bench walker if there is none), every lamp, and 'glow', a lamp with a light ring. --native uses a build of the same source for this computer, not the chip."""
import fcntl, json, subprocess, sys, time
sys.path.insert(0, "."); sys.stdout.reconfigure(line_buffering=True)
from pathlib import Path
import numpy as np
from forge import firmware as fw, hil, mjcf, train
from forge.assembly import ROOT, load, part

LIMIT = .5
CHIP = "esp32s3"


def subject(name):
    if name == "glow":                               # the lamp family with a light ring, so that the light is tested even when no machine here has one
        from forge.families.lamp import LampSpec, build
        m = build(LampSpec(name="glow", title="Glow", face="light")); return m, None, ROOT / ".tmp" / "firmware" / "glow"
    if name != "bench":
        m = load(name)      # a machine with another chip keeps its own build: this one is only for the emulator
        return m, fw.controller(m), (ROOT / "machines" / name / "build" / "firmware" if fw.chip_of(m) == CHIP else ROOT / ".tmp" / "firmware" / name)
    m = fw.bench(); out = ROOT / ".tmp" / "firmware" / "bench"; out.mkdir(parents=True, exist_ok=True); xml, meta = mjcf.build(m); (out / "robot.xml").write_text(xml)
    d = json.loads((ROOT / "firmware/bench_policy.json").read_text())["meta"]; d["stand_height"] = meta["root_height"]
    return m, train.Controller.load(ROOT / "firmware/bench_policy.json", out / "robot.xml", d), out


def safety(m, link, watched, bad):
    """Things a walk does not show: no command, a fall, a flat battery, a saved trim. Runs on the same chip after the walk."""
    R = np.array(fw.imu_matrix(m.meta.get("imu_axes", "+x+y+z")), float); up, side, nil = R.T @ [0, 0, 9.81], R.T @ [0, 9.81, 0], (0, 0, 0); J = m.joints
    def run(n, a=up, v=8.): 
        for _ in range(n): r = link.tick(a, nil, v)
        return r
    def need(ok, what): print("  ok  " if ok else "  FAIL", what); bad.append(what) if not ok else None
    ok = lambda s, w="ok": link.ask(s, lambda l: l.startswith((w, "ERR")))
    ok("stop"); run(150)
    ok("go nan 0 1"); need(run(5)[0] == "pose", "a garbage speed is ignored")
    ok("go 0.1 0 1"); a = run(20)[0]; b = run(150)[0]; need((a, b) == ("walk", "pose"), "it stops by itself when the phone goes silent")
    if fw.has_imu(m): fall(run, side, need)
    mode, us = run(1)
    j = J[-1]; a, b, tr = fw.servo_range(m, j); by = 5 if us[-1] + 5 / tr * (b - a) <= b else -5; ok(f"trim {j.name} {by}", "trim"); u2 = run(1)[1]      # a foot can stand at the end of its servo
    need(abs((u2 - us)[-1] - by / tr * (b - a)) < 1, f"trim moves {j.name} by {by} servo degrees")
    if link.boots:
        ok("save", "saved"); link.send("reboot"); link.handshake(); got = ok("trim", "trim"); need(f"{j.name}={by}.0" in got, "the trim survives a restart (flash)")
        run(8 * len(J) + 60); ok(f"trim {j.name} 0", "trim")
    if watched: battery(m, link, run, ok, need)


def fall(run, side, need):
    mode, us = run(40, side); need(mode == "fallen" and not us.any(), "on its side: every servo off within 0.8 s")
    run(20, side); mode, us = run(98); need(not us.any(), "and stays off until it is level and still"); run(260)
    mode, us = run(1); need(mode == "pose" and us.all(), "then stands again")


def battery(m, link, run, ok, need):
    J = m.joints
    for v, what in ((.3, "battery wire off, or its 100k open (0.3 V)"), (9.6, "47k open (9.6 V)")):         # planted: a broken solder joint
        run(50); ok("go 0.1 0 1"); walks = run(20)[0]; run(5, v=v); there = run(10)[0]; ok("go 0.1 0 1"); mode, us = run(30, v=v); n = 0
        while us.any() and n < 400: mode, us = run(1, v=v); n += 1
        ok("go 0.1 0 1"); a = run(30, v=v); r = ok("on"); b = run(30, v=v)
        need(walks == there == "walk" and mode == a[0] == b[0] == "nobatt" and not (us.any() or a[1].any() or b[1].any()) and r.startswith("ERR"), f"{what}: a 0.1 s gap is forgiven, then it stops, sits, lets the servos go and will not walk or wake")
        mode, us = run(60); need(mode == "off" and not us.any(), "  reading back: it stays limp until Wake"); ok("on"); mode, us = run(8 * len(J) + 60); need(mode == "pose" and us.all(), "  and Wake makes it stand")
    low = fw.v_low(m); run(50); mode, us = run(100, v=low + .15); need(mode == "pose" and us.all(), f"stays up at {low + .15:.2f} V")
    for _ in range(4): run(25, v=low - .6); mode, us = run(75)
    need(mode == "pose" and us.all(), "half-second dips under load do not sit it down")
    n, step, seen, before = 0, 0., False, us
    while (mode != "lowbatt" or us.any()) and n < 900:
        mode, us = run(1, v=low - .15); n += 1; seen |= mode == "lowbatt" and us.all(); on = (us > 0) & (before > 0)
        step = max([step, *(abs(fw.pulse_to_q(m, j, b) - fw.pulse_to_q(m, j, a)) * 50 for j, a, b, k in zip(J, before, us, on) if k)]); before = us
    need(seen and not us.any(), f"flat battery ({low - .15:.2f} V): sits, then lets every servo go, {n * .02:.0f} s in all"); need(step < 1, f"and sits slowly (fastest joint {step:.2f} rad/s)")
    ok("go 0.1 0 1"); mode, us = run(50, v=low - .15); need(mode == "lowbatt" and not us.any() and ok("on").startswith("ERR"), "and will not walk or wake until it is charged")
    n = 0                                                         # an unloaded battery recovers a little: that must not keep it awake
    while mode != "asleep" and n < 2000: mode, us = run(1, v=low + .2); n += 1
    need(mode == "asleep" and 500 < n < 1500, f"then switches itself off, {n * .02:.0f} s later, though the battery reads {low + .2:.1f} V again")
    if link.boots:
        said = []; link.send("status"); end = time.time() + 12
        while time.time() < end:
            try: l = link.line(1)
            except RuntimeError: break
            if l: said.append(l)
        need(any(l.startswith("asleep") for l in said) and not any("mode=" in l or "ready" in l or "Guru" in l for l in said), f"the chip says so and is gone: no answer, no restart {said[-3:]}")


def cold(m, exe, need):
    """Switched on with a flat battery or a broken wire: no servo may ever get power. Native build, because it takes 10 simulated minutes."""
    up = np.array(fw.imu_matrix(m.meta.get("imu_axes", "+x+y+z")), float).T @ [0, 0, 9.81]
    for v, mode, longest in ((fw.v_low(m) - .3, "lowbatt", 1700), (.0, "nobatt", 30100)):
        l = hil.Link([str(exe)]); seen, power, n = set(), False, 0
        try:
            while "asleep" not in seen and n < longest: a, us = l.tick(up, (0, 0, 0), v); seen.add(a); power |= us.any(); n += 1
        finally: l.close()
        need(seen == {"start", mode, "asleep"} and not power, f"switched on at {v:.1f} V: no servo is ever powered, asleep after {n * .02:.0f} s")

def registers(m, size, want, out, bad):
    """Reads what the binary writes into the chip's PWM and pin registers: right pin, right width, for a different trim on every joint."""
    t = out / "flash-trace.log"; t.unlink(missing_ok=True); link = hil.qemu(size["bin"], CHIP, out / "flash-trace.bin", ["-trace", "memory_region_ops_write", "-D", str(t)]); n = len(m.joints)
    up = np.array(fw.imu_matrix(m.meta.get("imu_axes", "+x+y+z")), float).T @ [0, 0, 9.81]
    try:
        for i, j in enumerate(m.joints):          # a joint that stands at the end of its servo is trimmed the other way: past the end all pulses are equal
            deg = j.centre_deg + j.sign * np.degrees(m.stand.get(j.name, 0.)); by = i + 2 if deg + n + 2 < fw.servo_range(m, j)[2] else -(i + 2); link.ask(f"trim {j.name} {by}", lambda l: l.startswith("trim"), 40)
        for _ in range(8 * n + 30): told = link.tick(up, (0, 0, 0), 8.0)[1]
    finally: link.close()
    pins, frames = hil.pwm_registers(t, n); t.unlink()
    ok = pins == want and bool(frames) and np.allclose(frames[-1], told) and told.all() and len(set(told)) == n
    print("  ok  " if ok else "  FAIL", f"the PWM hardware registers hold the reported pulses, each on its own pin: {dict(zip(pins, frames[-1] if frames else []))}")
    if not ok: bad.append(f"PWM registers: pins {pins} for {want}, pulses {frames[-1:]} for {told}")


def still(m, link, wiring, bad):
    """A body that does not walk: every pose, the pad, its idle life and its light. Returns (worst joint error in degrees, where)."""
    J = m.joints; worst = [0., None]; ok = lambda s, w="ok": link.ask(s, lambda l: l.startswith((w, "ERR")))
    def need(good, what): print("  ok  " if good else "  FAIL", what); bad.append(what) if not good else None
    def run(n):
        for _ in range(n): r = link.tick((0, 0, 9.81), (0, 0, 0), 0.)
        return np.array([fw.pulse_to_q(m, j, u) for j, u in zip(J, r[1])]), r[1]
    def near(q, want, where):
        e = float(np.degrees(np.abs(q - want)).max()); worst[:] = [e, where] if e > worst[0] else worst
    first = [int((link.tick((0, 0, 9.81), (0, 0, 0), 0.)[1] > 0).sum()) for _ in range(8 * len(J) + 30)]
    need(first[0] == 1 and max(np.diff(first)) <= 1 and first[-1] == len(J), "servos switch on one at a time")
    for name, p in {"stand": m.stand, **m.poses, "zero": {}}.items(): ok(f"pose {name}"); near(run(110)[0], np.array([p.get(j.name, 0.) for j in J]), f"pose {name}")
    a = run(1)[0]; b = run(1500)[0]; need(np.allclose(a, b), "Centre holds still for as long as you like")
    names = [j.name for j in J]
    if {"pan", "tilt"} <= set(names):
        for x, y in ((1, 1), (-1, -1), (.5, -.5), (0, 0)):
            ok(f"look {x} {y} 3"); want = np.zeros(len(J))
            for n, v in (("pan", x), ("tilt", y)): j = J[names.index(n)]; want[names.index(n)] = v * (j.hi if v > 0 else -j.lo)
            near(run(100)[0], want, f"look {x} {y}")
        need("ERR" in ok("look nan 0") and "ERR" in ok("look 1"), "garbage from the pad is refused")
        ok("life on"); q = np.array([run(1)[0] for _ in range(2500)]); v = np.diff(q, axis=0) * 50; lo, hi = np.array([[j.lo, j.hi] for j in J]).T
        moving = np.abs(v).max(1) > .03; starts = int((np.diff(moving.astype(int)) == 1).sum()); jump = float(np.abs(np.diff(np.convolve(np.abs(v).max(1), np.ones(5) / 5, "valid"))).max())
        need(6 <= starts <= 40 and .2 < moving.mean() < .8, f"left alone for 50 s it looks around: {starts} looks, moving {100 * moving.mean():.0f}% of the time")
        need((q >= lo).all() and (q <= hi).all() and np.ptp(q, axis=0).min() > .2 and np.abs(v).max() < .9 and jump < .12, f"slowly and inside its limits: fastest {np.abs(v).max():.2f} rad/s, range {np.degrees(q.min(0)).round()} to {np.degrees(q.max(0)).round()} deg")
        ok("life off"); run(300); a = run(1)[0]; need(np.allclose(a, run(400)[0]), "life off: it keeps still")
    if wiring["light"]:
        n, top = wiring["light"][1:]; lev = lambda s: int(ok(s, "light").split("level=")[1].split()[0])
        ok("light on", "light"); ok("light 100", "light"); run(100); full = lev("light"); ok("light 30", "light"); run(100); dim = lev("light"); ok("light off", "light"); a = lev("light"); run(5); mid = lev("light"); run(100); off = lev("light")
        amps = n * full / 255 * fw.RING["white_a"] + part("led_ring_12_warm")["electrical"]["i_idle_a"]
        need(full == top and amps <= part("led_ring_12_warm")["electrical"]["i_run_a"] and 0 < dim < full / 4, f"light: full is level {full} of 255, {amps:.3f} A by the ring's record; 30% is level {dim}"); need(a >= mid > off == 0, f"and fades out: {a}, {mid} after 0.1 s, {off}")
    j = J[-1]; ok("pose zero"); run(100); u = run(1)[1]; ok(f"trim {j.name} 5", "trim"); u2 = run(1)[1]; lo, hi, tr = fw.servo_range(m, j); need(abs((u2 - u)[-1] - 5 / tr * (hi - lo)) < 1, f"trim moves {j.name} by 5 servo degrees")
    if link.boots:
        ok("save", "saved"); link.send("reboot"); link.handshake(); need(f"{j.name}=5.0" in ok("trim", "trim"), "the trim survives a restart (flash)"); ok(f"trim {j.name} 0", "trim")
    ok("off"); need(not run(1)[1].any(), "Motors off lets both servos go")
    return worst


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("-")]; nat = "--native" in sys.argv; bad = []
    if not names:
        names = [p.parent.parent.name for p in sorted((ROOT / "machines").glob("*/build/policy.json"))] or ["bench"]
        names += [p.parent.name for p in sorted((ROOT / "machines").glob("*/design.py")) if "families.lamp" in p.read_text()] + ["glow"]
    for name in names:
        t = time.time(); m, c, out = subject(name); out.mkdir(parents=True, exist_ok=True); lock = open(out / "flash-lock", "w"); fcntl.flock(lock, fcntl.LOCK_EX)      # one check per machine at a time: they share the flash images
        d, wiring = fw.generate(m, out, CHIP, c); size = None
        def link(sketch, tag):
            if nat: return hil.native(sketch, out / f"native-{tag}")
            nonlocal size; size = fw.compile(sketch, CHIP); return hil.qemu(size["bin"], CHIP, out / f"flash-{tag}.bin")
        who = "native build" if nat else f"{CHIP} binary in QEMU"
        l = link(d, "good")
        if size: print(f"{name}: flash {size['flash'] / 1024:.0f} KB of {size['flash_max'] / 1024:.0f}, RAM {size['ram'] / 1024:.0f} KB of {size['ram_max'] / 1024:.0f}; ready after {time.time() - t:.0f} s")
        try:
            if c is None:
                e, where = still(m, l, wiring, bad); print(f"{name}, {who}: worst joint error {e:.3f} deg ({where}); it does not walk")
                if e >= LIMIT: bad.append(f"{name}: joint error {e:.2f} deg at {where}")
                raise StopIteration
            t = time.time(); r = hil.fly(m, c, l); w = time.time() - t; ref = hil.fly(m, c)
            print(f"{name}, {who}: {r['ticks']} ticks in {w:.0f} s, worst joint error {r['worst_deg']:.3f} deg {r['worst']}, rms {r['rms_deg']:.3f}")
            for k, v in r["legs"].items(): print(f"  {k:6} moved {v['dist']:.2f} m, turned {v['turn_deg']:+.0f} deg   (simulation's own controller: {ref['legs'][k]['dist']:.2f} m, {ref['legs'][k]['turn_deg']:+.0f} deg)")
            if r["fell"]: bad.append(f"{name}: {r['fell']}")
            if r["worst_deg"] >= LIMIT: bad.append(f"{name}: joint error {r['worst_deg']:.2f} deg")
            if not r["one_at_a_time"]: bad.append(f"{name}: the servos did not start one at a time")
            L, F = r["legs"], ref["legs"]
            if "turn" in L and not (L["walk"]["dist"] > .7 * F["walk"]["dist"] > .1 and L["turn"]["turn_deg"] > .6 * F["turn"]["turn_deg"] > 5): bad.append(f"{name}: it does not walk or turn like the simulation")
            safety(m, l, wiring["vbat"] >= 0, bad)
            if nat and wiring["vbat"] >= 0: cold(m, out / "native-good", lambda k, w: (print("  ok  " if k else "  FAIL", w), k or bad.append(w)))
        except StopIteration: pass
        finally: l.close()
        if size: registers(m, size, wiring["servo"], out, bad)
        # the check must be able to fail: turn one servo round in config.h, compile that, fly it
        s = d.parent / "wrong-sign" / m.name; s.mkdir(parents=True, exist_ok=True)
        for f in d.iterdir():
            text = f.read_text()
            if f.name == "config.h":
                j = next(j for j in m.joints if j.name == (c.meta["joints"][1] if c else m.joints[0].name)); a = f'{{"{j.name}", '; i = text.index(a); k = text.index("\n", i); row = text[i:k].split(", ")
                row[2] = "-1.f" if row[2] == "1.f" else "1.f"; text = text[:i] + ", ".join(row) + text[k:]
            if not (s / f.name).exists() or (s / f.name).read_text() != text: (s / f.name).write_text(text)
        l = link(s, "wrong")
        try:
            if c: r = hil.fly(m, c, l)
            else:
                import contextlib, io
                with contextlib.redirect_stdout(io.StringIO()): r = dict(worst_deg=still(m, l, wiring, [])[0], fell="it turned the wrong way")
        finally: l.close()
        caught = r["worst_deg"] > LIMIT; print(f"{name}, planted wrong sign on {j.name}: worst joint error {r['worst_deg']:.0f} deg, {r['fell'] or 'still up'} -> {'caught' if caught else 'NOT CAUGHT'}")
        if not caught: bad.append(f"{name}: a wrong sign went unnoticed")
    print("C7 FAIL: " + "; ".join(bad) if bad else f"C7 ok: {', '.join(names)}, {'native build only, NOT the chip binary' if nat else 'the chip binary matches and walks'}"); return bool(bad)


if __name__ == "__main__": sys.exit(main())
