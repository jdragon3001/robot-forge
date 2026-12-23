"""C7: the compiled ESP32-S3 binary, running in Espressif's QEMU and fed only simulated IMU readings, moves the joints like the
simulation's controller (under 0.5 deg) and walks the MuJoCo robot; and a wrong sign in config.h is caught.

    uv run python checks/c7_firmware.py [machine ...] [--native]

Without names: every machine with a trained walk, or the bench walker if there is none. --native uses a build of the same source for this computer, not the chip."""
import json, subprocess, sys, time
sys.path.insert(0, ".")
from pathlib import Path
import numpy as np
from forge import firmware as fw, hil, mjcf, train
from forge.assembly import ROOT, load

LIMIT = .5
CHIP = "esp32s3"


def subject(name):
    if name != "bench":
        m = load(name); return m, fw.controller(m), ROOT / "machines" / name / "build" / "firmware"
    m = fw.bench(); out = ROOT / ".tmp" / "firmware" / "bench"; out.mkdir(parents=True, exist_ok=True); xml, meta = mjcf.build(m); (out / "robot.xml").write_text(xml)
    d = json.loads((ROOT / "firmware/bench_policy.json").read_text())["meta"]; d["stand_height"] = meta["root_height"]
    return m, train.Controller.load(ROOT / "firmware/bench_policy.json", out / "robot.xml", d), out


def safety(m, link, bad):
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
    mode, us = run(40, side); need(mode == "fallen" and not us.any(), "on its side: every servo off within 0.8 s")
    run(20, side); mode, us = run(98); need(not us.any(), "and stays off until it is level and still"); run(260)
    mode, us = run(1); need(mode == "pose" and us.all(), "then stands again")
    j = J[-1]; ok(f"trim {j.name} 5", "trim"); u2 = run(1)[1]; a, b, tr = fw.servo_range(m, j)
    need(abs((u2 - us)[-1] - 5 / tr * (b - a)) < 1, f"trim moves {j.name} by 5 servo degrees")
    if link.boots:
        ok("save", "saved"); link.send("reboot"); link.handshake(); got = ok("trim", "trim"); need(f"{j.name}=5.0" in got, "the trim survives a restart (flash)")
        run(8 * len(J) + 60); ok(f"trim {j.name} 0", "trim")
    low = fw.v_low(m); run(50); mode, us = run(100, v=low + .15); need(mode == "pose" and us.all(), f"stays up at {low + .15:.2f} V")
    for _ in range(4): run(25, v=low - .6); mode, us = run(75)
    need(mode == "pose" and us.all(), "half-second dips under load do not sit it down")
    n, step, seen, before = 0, 0., False, us
    while (mode != "lowbatt" or us.any()) and n < 900:
        mode, us = run(1, v=low - .15); n += 1; seen |= mode == "lowbatt" and us.all(); on = (us > 0) & (before > 0)
        step = max([step, *(abs(fw.pulse_to_q(m, j, b) - fw.pulse_to_q(m, j, a)) * 50 for j, a, b, k in zip(J, before, us, on) if k)]); before = us
    need(seen and not us.any(), f"flat battery ({low - .15:.2f} V): sits, then lets every servo go, {n * .02:.0f} s in all"); need(step < 1, f"and sits slowly (fastest joint {step:.2f} rad/s)")
    ok("go 0.1 0 1"); mode, us = run(50, v=low - .15); need(mode == "lowbatt" and not us.any(), "and will not walk again until it is charged")

def registers(m, size, out, bad):
    """Reads what the binary writes into the chip's PWM and pin registers: right pin, right width, for a different trim on every joint."""
    t = out / "flash-trace.log"; t.unlink(missing_ok=True); link = hil.qemu(size["bin"], CHIP, out / "flash-trace.bin", ["-trace", "memory_region_ops_write", "-D", str(t)]); n = len(m.joints)
    up = np.array(fw.imu_matrix(m.meta.get("imu_axes", "+x+y+z")), float).T @ [0, 0, 9.81]
    try:
        for i, j in enumerate(m.joints): link.ask(f"trim {j.name} {i + 2}", lambda l: l.startswith("trim"), 40)
        for _ in range(8 * n + 30): told = link.tick(up, (0, 0, 0), 8.0)[1]
    finally: link.close()
    pins, frames = hil.pwm_registers(t, n); t.unlink(); want = [fw.pin_no(j.pin) for j in m.joints]
    ok = pins == want and bool(frames) and np.allclose(frames[-1], told) and told.all() and len(set(told)) == n
    print("  ok  " if ok else "  FAIL", f"the PWM hardware registers hold the reported pulses, each on its own pin: {dict(zip(pins, frames[-1] if frames else []))}")
    if not ok: bad.append(f"PWM registers: pins {pins} for {want}, pulses {frames[-1:]} for {told}")


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("-")]; nat = "--native" in sys.argv; bad = []
    names = names or [p.parent.parent.name for p in sorted((ROOT / "machines").glob("*/build/policy.json"))] or ["bench"]
    for name in names:
        t = time.time(); m, c, out = subject(name); d, _ = fw.generate(m, out, CHIP, c); size = None
        def link(sketch, tag):
            if nat: return hil.native(sketch, out / f"native-{tag}")
            nonlocal size; size = fw.compile(sketch, CHIP); return hil.qemu(size["bin"], CHIP, out / f"flash-{tag}.bin")
        who = "native build" if nat else f"{CHIP} binary in QEMU"
        l = link(d, "good")
        if size: print(f"{name}: flash {size['flash'] / 1024:.0f} KB of {size['flash_max'] / 1024:.0f}, RAM {size['ram'] / 1024:.0f} KB of {size['ram_max'] / 1024:.0f}; ready after {time.time() - t:.0f} s")
        try:
            t = time.time(); r = hil.fly(m, c, l); w = time.time() - t; ref = hil.fly(m, c)
            print(f"{name}, {who}: {r['ticks']} ticks in {w:.0f} s, worst joint error {r['worst_deg']:.3f} deg {r['worst']}, rms {r['rms_deg']:.3f}")
            for k, v in r["legs"].items(): print(f"  {k:6} moved {v['dist']:.2f} m, turned {v['turn_deg']:+.0f} deg   (simulation's own controller: {ref['legs'][k]['dist']:.2f} m, {ref['legs'][k]['turn_deg']:+.0f} deg)")
            if r["fell"]: bad.append(f"{name}: {r['fell']}")
            if r["worst_deg"] >= LIMIT: bad.append(f"{name}: joint error {r['worst_deg']:.2f} deg")
            if not r["one_at_a_time"]: bad.append(f"{name}: the servos did not start one at a time")
            L, F = r["legs"], ref["legs"]
            if "turn" in L and not (L["walk"]["dist"] > .7 * F["walk"]["dist"] > .1 and L["turn"]["turn_deg"] > .6 * F["turn"]["turn_deg"] > 5): bad.append(f"{name}: it does not walk or turn like the simulation")
            safety(m, l, bad)
        finally: l.close()
        if size: registers(m, size, out, bad)
        # the check must be able to fail: turn one servo round in config.h, compile that, fly it
        s = d.parent / "wrong-sign" / m.name; s.mkdir(parents=True, exist_ok=True)
        for f in d.iterdir():
            text = f.read_text()
            if f.name == "config.h":
                j = next(j for j in m.joints if j.name == c.meta["joints"][1]); a = f'{{"{j.name}", '; i = text.index(a); k = text.index("\n", i); row = text[i:k].split(", ")
                row[2] = "-1.f" if row[2] == "1.f" else "1.f"; text = text[:i] + ", ".join(row) + text[k:]
            if not (s / f.name).exists() or (s / f.name).read_text() != text: (s / f.name).write_text(text)
        l = link(s, "wrong")
        try: r = hil.fly(m, c, l)
        finally: l.close()
        caught = r["worst_deg"] > LIMIT; print(f"{name}, planted wrong sign on {j.name}: worst joint error {r['worst_deg']:.0f} deg, {r['fell'] or 'still up'} -> {'caught' if caught else 'NOT CAUGHT'}")
        if not caught: bad.append(f"{name}: a wrong sign went unnoticed")
    print("C7 FAIL: " + "; ".join(bad) if bad else f"C7 ok: {', '.join(names)}, {'native build only, NOT the chip binary' if nat else 'the chip binary matches and walks'}"); return bool(bad)


if __name__ == "__main__": sys.exit(main())
