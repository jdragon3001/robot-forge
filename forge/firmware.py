"""Machine -> firmware for its chip.  uv run python -m forge.firmware <machine> [--no-compile] [--chip esp32s3] [--upload PORT]

Writes machines/<m>/build/firmware/<m>/ (sketch, config.h from the CAD, policy.h from the trained walk), compiles it with
arduino-cli, and saves flash and RAM use in build/firmware/size.json. Hand-written sources: firmware/robot/."""
from __future__ import annotations
import argparse, fcntl, json, math, os, re, shutil, subprocess, sys
from pathlib import Path
from . import tools
from .assembly import Machine, ROOT, load, part

SRC = ROOT / "firmware" / "robot"
CORE = "4.0.0"                                       # esp32 Arduino core the project is proven with
LIBS = ["Adafruit SSD1306"]
BOARDS = {  # chip -> board options, pins free for servos in order, i2c, battery pin (ADC1: ADC2 dies when Wi-Fi is on), banned pins
    "esp32s3": dict(fqbn="esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=4M,PartitionScheme=default", servo=(2, 4, 5, 6, 7, 8, 9, 10, 13), sda=11, scl=12, vbat=1,   # Waveshare ESP32-S3-Zero, as in firmware/pins.json
                    adc1=range(1, 11), bad={0: "boot button", 3: "strapping pin", 19: "USB", 20: "USB", 21: "the board's RGB light", 43: "serial TX", 44: "serial RX", 45: "sets the flash voltage at boot", 46: "boot mode",
                             **{p: "flash and PSRAM" for p in range(26, 38)}}, last=48),
    "esp32s2": dict(fqbn="esp32:esp32:lolin_s2_mini", servo=(1, 2, 4, 6, 8, 10, 13, 14), sda=33, scl=35, vbat=3, adc1=range(1, 11),   # no emulator exists for this one
                    bad={0: "boot button", 19: "USB", 20: "USB", 45: "sets the flash voltage at boot", 46: "input only", **{p: "flash" for p in range(26, 33)}}, last=46),
    "esp32": dict(fqbn="esp32:esp32:esp32:PartitionScheme=default", servo=(13, 14, 16, 17, 18, 19, 23, 25, 26, 27), sda=21, scl=22, vbat=34,
                  adc1=range(32, 40), bad={0: "boot button", 1: "UART", 3: "UART", 12: "sets the flash voltage at boot", **{p: "flash" for p in range(6, 12)}, **{p: "input only" for p in range(34, 40)}}, last=39),
    "xiao": dict(like="esp32s3", fqbn="esp32:esp32:XIAO_ESP32S3:PSRAM=opi", servo=(), sda=5, scl=6, vbat=1, adc1=range(1, 11),      # XIAO ESP32-S3 Sense: only these pins come out, and the camera has the rest
                 bad={p: "not on this board's edge, or used by its camera" for p in range(49) if p not in (1, 2, 3, 4, 5, 6, 7, 8, 9, 43, 44)}, last=48),
}


class PinError(ValueError): ...


EDGES = ("fl", "fr", "rl", "rr")
IMU = ("imusda", "imuscl", "imupower")      # a motion sensor with data wires of its own, fed by a pin


def chip_of(m: Machine):
    """The chip on the board the design holds."""
    if m.meta.get("chip"): return m.meta["chip"]
    t = " ".join(str(x) for x in [*(i.part for i in m.items), *(p[0] for p in m.extra_parts), *(a for n in m.nets for a in n[:2])]).lower()
    if "xiao_s3_sense" in t: return "xiao"
    return "esp32s2" if re.search(r"s2[_-]?mini|esp32[_-]?s2", t) else "esp32s3"


def i2c_servos(m): return any(re.search(r"pca9685", i.part or "") for i in m.items)


def pin_no(p):
    m = re.search(r"(\d+)\s*$", str(p)); return int(m[1]) if m else None


def assign_pins(m: Machine, chip):
    """Pins from the design; a machine without any gets the board's defaults. Refuses pins that cannot work."""
    own = chip_of(m); other = chip != own and BOARDS[own].get("like") != chip; b = BOARDS[chip if other else own]; notes = []; hub = i2c_servos(m)
    have = [None if other and not hub else pin_no(j.pin) for j in m.joints]
    if all(p is None for p in have): have = list(b["servo"][:len(have)]); notes.append("servo pins: board defaults " + (f"(the design is for {chip_of(m)})" if other else "(the design names none)"))
    if None in have or len(have) != len(m.joints): raise PinError(f"joints without a pin: {[j.name for j, p in zip(m.joints, have) if p is None] or 'too many joints'}")
    low = {} if other else {str(k).lower(): pin_no(v) for k, v in m.pins.items()}
    def find(*names):
        for k, v in low.items():
            if v is not None and any(n in re.split(r"[^a-z0-9]+", k) for n in names): return v
    sda, scl, vb = find("sda"), find("scl"), find("vbat", "battery", "vsense", "batt")
    if sda is None: sda = b["sda"]; notes.append("sda: board default")
    if scl is None: scl = b["scl"]; notes.append("scl: board default")
    if vb is None: notes.append("battery is not watched: the design has no 'vbat' pin")
    used = {}
    for name, p in [*(() if hub else ((j.name, p) for j, p in zip(m.joints, have))), ("sda", sda), ("scl", scl), ("vbat", vb), *((f"{a}_{n}", low[f"{a}_{n}"]) for a in ("eye", "power") for n in EDGES if f"eye_{n}" in low), *((k, low[k]) for k in IMU if k in low)]:
        if p is None: continue
        if p in used: raise PinError(f"GPIO{p} is used by both {used[p]} and {name}")
        if p > b["last"] or (p in b["bad"] and not (name == "vbat" and b["bad"][p] == "input only")): raise PinError(f"{name} on GPIO{p}: {b['bad'].get(p, 'no such pin')}")
        used[p] = name
    if hub and (len(set(have)) < len(have) or not set(have) <= set(range(16))): raise PinError(f"sockets of the servo board: {have}")
    if vb is not None and vb not in b["adc1"]: raise PinError(f"vbat on GPIO{vb}: only ADC1 pins work while Wi-Fi is on")
    lit = None if other else light_of(m)
    if lit:
        if lit[0] in used or lit[0] in b["bad"]: raise PinError(f"light on GPIO{lit[0]}: {b['bad'].get(lit[0]) or 'used by ' + used[lit[0]]}")
    return dict(light=lit, servo=have, edge=[[low[f"{a}_{n}"] for n in EDGES] for a in ("eye", "power")] if f"eye_{EDGES[0]}" in low else None, imu=[low.get(k, -1) for k in IMU], sda=sda, scl=scl, vbat=-1 if vb is None else vb, notes=notes)


def imu_matrix(axes="+x+y+z"):
    """'-y+x+z' : body x is the chip's -y, body y the chip's +x, body z the chip's +z. Must be a rotation, not a mirror."""
    t = re.findall(r"([+-])([xyz])", axes); R = [[(1 if s == "+" else -1) * (a == c) for c in "xyz"] for s, a in t]
    det = sum(R[0][i] * (R[1][(i + 1) % 3] * R[2][(i + 2) % 3] - R[1][(i + 2) % 3] * R[2][(i + 1) % 3]) for i in range(3)) if len(R) == 3 else 0
    if det != 1: raise ValueError(f"imu_axes {axes!r} is not a rotation")
    return R


BATTERY = json.loads((ROOT / "firmware" / "pins.json").read_text())["battery"]


RING = dict(n=12, white_a=0.018)                     # parts/led_ring_12_warm.yaml: 12 LEDs, 18 mA each on the warm white channel (read)


def light_of(m: Machine):
    """(pin, LEDs, highest brightness 0..255 that keeps the ring inside the current its record allows), or None."""
    if not any(i.part == "led_ring_12_warm" for i in m.items): return None
    p = next((pin_no(v) for k, v in m.pins.items() if str(k).lower() in ("light", "led", "led_ring")), None)
    if p is None: raise PinError("the design has a light ring but no 'light' pin")
    e = part("led_ring_12_warm")["electrical"]
    return p, RING["n"], min(255, int(255 * (e["i_run_a"] - e["i_idle_a"]) / (RING["n"] * RING["white_a"])))


def has_imu(m: Machine): return bool(m.meta.get("imu_axes")) or any(re.search(r"imu|mpu", i.part or "") for i in m.items)


def v_low(m):
    """Battery volts, filtered under load, at which the robot sits down. A 2S machine never goes below what its converter needs."""
    v = m.supply.get("v_batt_low"); return max(float(v), BATTERY["sit_below_v"]) if v and v > 5 else float(v or BATTERY["sit_below_v"])


def servo_range(m, j):
    """(us at 0 deg, us at full travel, travel deg)."""
    s = part(j.part).get("servo") or {}; us = m.meta.get("pulse_us") or s.get("pulse_us") or (500, 2500)
    return float(us[0]), float(us[1]), float(s.get("travel_deg", 180))


def pulse_to_q(m, j, us):
    """What a real servo does with a pulse, by the CAD: the check's own reading, independent of the firmware."""
    a, b, tr = servo_range(m, j); return math.radians(((us - a) / (b - a) * tr - j.centre_deg) * j.sign)


def config_h(m: Machine, chip, walk=None):
    """walk: dict(joints, v_ref, half_track) of the policy, or None."""
    P = assign_pins(m, chip); f = lambda v: f"{float(v):.7g}" + ("" if any(c in f"{float(v):.7g}" for c in ".en") else ".") + "f"
    names = [j.name for j in m.joints]; rows = []
    for j, p in zip(m.joints, P["servo"]):
        a, b, tr = servo_range(m, j)
        ends = sorted(j.sign * math.radians(d - j.centre_deg) for d in (0, tr)); lo, hi = max(j.lo, ends[0]), min(j.hi, ends[1])      # what this servo can reach
        if lo >= hi: raise ValueError(f"{j.name}: its servo cannot reach any of {j.lo:.2f}..{j.hi:.2f} rad: change centre_deg")
        if lo > j.lo + .01 or hi < j.hi - .01: P["notes"].append(f"{j.name}: the servo ends at {math.degrees(lo):.0f}..{math.degrees(hi):.0f} deg, inside the design's {math.degrees(j.lo):.0f}..{math.degrees(j.hi):.0f}")
        rows.append(f'  {{"{j.name}", {p}, {f(j.sign)}, {f(j.centre_deg)}, {f(lo)}, {f(hi)}, {f(a)}, {f(b)}, {f(tr)}}},')
    poses = {"stand": m.stand, "zero": {}, **m.poses}
    for n, p in poses.items():
        if set(p) - set(names): raise ValueError(f"pose {n}: unknown joints {set(p) - set(names)}")
        for j in m.joints:
            if not j.lo - 1e-3 <= p.get(j.name, 0) <= j.hi + 1e-3: raise ValueError(f"pose {n}: {j.name} is outside its limits")
    pn = list(poses); sit = next((pn.index(k) for k in (m.meta.get("flat_pose"), "sit", "lie_down", "crouch", "rest", "lie") if k in pn), 0)
    lit = P["light"] or (-1, 0, 0); still = bool(m.meta.get("fixed_base")) and {"pan", "tilt"} <= set(names)
    low = v_low(m); esc = lambda s: re.sub(r"[^A-Za-z0-9 _-]", "", s)[:20] or "robot"
    s = f"""// Generated by forge/firmware.py from machines/{m.name}. Do not edit: change the design and generate again.
#pragma once
#include <stdint.h>
#define ROBOT_NAME "{esc(m.title.split(',')[0])}"
#define NJ {len(names)}
struct JointCfg {{ const char *name; int8_t pin; float sign, centre, lo, hi, us0, us1, travel; }};   // centre: servo degrees at the design pose
static const JointCfg JOINT[NJ] = {{
{chr(10).join(rows)}
}};
#define PIN_SDA {P['sda']}
#define PIN_SCL {P['scl']}
#define PIN_VBAT {P['vbat']}
#define IMU_SDA {P['imu'][0]}   // -1: on the same two wires as everything else
#define IMU_SCL {P['imu'][1]}
#define IMU_POWER {P['imu'][2]}
#define SERVO_I2C {int(i2c_servos(m))}   // the servos hang on a PCA9685, not on the chip's own pins
#define HAS_FACE {int(bool(m.meta.get('face', True)))}
#define HAS_CAM {(1 + bool(m.meta.get('cam_over'))) if chip == 'xiao' else 0}   // 2: the camera is mounted upside down
#define N_EDGE {4 if P['edge'] else 0}   // sensors that look for the edge of the desk
{('static const uint8_t EDGE_PIN[4] = {' + ', '.join(map(str, P['edge'][0])) + '}, EDGE_POWER[4] = {' + ', '.join(map(str, P['edge'][1])) + '};') if P['edge'] else ''}
static const float SAG_V = {f(m.meta.get('sag_v', 0))};   // the battery drops by this much when many motors are blocked. 0: not watched
#define OLED_ADDR {m.meta.get('oled_addr', '0x3C')}
#define OLED_ROT {int(m.meta.get('oled_rot', 0))}
static const float VBAT_DIV = {f(m.meta.get('vbat_div', BATTERY['divider']))}, VBAT_LOW = {f(low)}, VBAT_BACK = 0.5f, VBAT_NONE = {f(BATTERY["no_reading_below_v"])}, VBAT_HIGH = {f(BATTERY["impossible_above_v"])}, TRIM_MAX = 20.f;
static const float IMU_R[3][3] = {{{', '.join('{' + ', '.join(f(v) for v in r) + '}' for r in imu_matrix(m.meta.get('imu_axes', '+x+y+z')))}}};   // body axes from chip axes
#define HAS_IMU {int(has_imu(m))}
#define FACE_EYES {['round', 'sleepy', 'happy', 'sharp'].index(m.meta.get('eyes', 'round'))}   // 0 round, 1 sleepy, 2 happy, 3 sharp: how the eyes look when nothing else is going on
#define FIXED_BASE {int(still)}   // stays where it is and looks around with these two joints
#define J_PAN {names.index("pan") if still else -1}
#define J_TILT {names.index("tilt") if still else -1}
#define LED_PIN {lit[0]}
#define LED_N {lit[1]}
#define LED_MAX {lit[2]}
#define N_POSES {len(pn)}
#define POSE_ZERO {pn.index("zero")}
#define POSE_STAND 0
#define POSE_SIT {sit}
static const char *const POSE_NAME[N_POSES] = {{{', '.join(f'"{re.sub("[^A-Za-z0-9_]", "_", n)}"' for n in pn)}}};
static const float POSE[N_POSES][NJ] = {{
{chr(10).join('  {' + ', '.join(f(p.get(n, 0)) for n in names) + '},' for p in poses.values())}
}};
"""
    if walk:
        if set(walk["joints"]) - set(names): raise ValueError(f"the walk was trained for other joints: {walk['joints']}")
        s += f"""#define HAS_WALK 1
#include "policy.h"
static const int WALK_MAP[WALK_J] = {{{', '.join(str(names.index(n)) for n in walk['joints'])}}};
static const float VX_MAX = {f(walk['v_ref'])}, WZ_MAX = {f(min(1.0, walk['v_ref'] / walk['half_track']))};
"""
    else: s += "#define HAS_WALK 0\nstatic const float VX_MAX = 0, WZ_MAX = 0;\n"
    return s, P


def generate(m: Machine, out: Path, chip="esp32s3", ctrl=None):
    """Write the sketch folder out/<name>/. ctrl: forge.train.Controller, or None for a machine that only poses."""
    d = Path(out) / m.name; d.mkdir(parents=True, exist_ok=True); walk = None
    if ctrl is not None:
        from . import train
        mj, base = train._walk_model(ctrl.xml, ctrl.meta)
        walk = dict(joints=ctrl.meta["joints"], v_ref=ctrl.v_ref, half_track=train._find_legs(mj, ctrl.meta, base)["half_track"])
    cfg, pins = config_h(m, chip, walk); keep = {f"{m.name}.ino", "config.h"}
    def put(name, text):                             # unchanged files keep their date, so the compiler skips them
        keep.add(name); p = d / name
        if not p.exists() or p.read_text() != text: p.write_text(text)
    for f in SRC.iterdir(): put(f"{m.name}.ino" if f.name == "robot.ino" else f.name, f.read_text())
    put("config.h", cfg)
    if walk: t = Path(out) / "policy.tmp"; train.export_c(ctrl, t); put("policy.h", t.read_text()); t.unlink()
    for f in d.iterdir():
        if f.is_file() and f.name not in keep: f.unlink()
    return d, pins


STAGE = ROOT / "firmware" / ".arduino" / "stage"


def _cli(*a, **k):
    env = dict(os.environ, ARDUINO_DIRECTORIES_USER=str(ROOT / "firmware" / ".arduino"))
    return subprocess.run([tools.need("arduino-cli"), *a], env=env, capture_output=True, text=True, **k)


def compile(sketch: Path, chip="esp32s3", jobs=3, fqbn=None, place=None, libs=None):
    """Returns dict(bin=merged flash image, flash, flash_max, ram, ram_max)."""
    if not tools.find("arduino-cli"): sys.exit("arduino-cli is missing: brew install arduino-cli (Linux: arduino.cc/en/software)")
    have = _cli("lib", "list", "--format", "json").stdout
    for l in libs or LIBS:
        if f'"{l.split("@")[0]}"' not in have:
            r = _cli("lib", "install", l)
            if r.returncode: sys.exit(r.stderr)
    out = sketch.parent / f"bin-{chip}"; shutil.rmtree(out, ignore_errors=True)
    # every machine is compiled at one fixed place, so Wi-Fi and the other libraries are built once per chip and not once per robot
    work = STAGE / (place or chip); stage = work / "robot"; stage.mkdir(parents=True, exist_ok=True); lock = open(work / "lock", "w"); fcntl.flock(lock, fcntl.LOCK_EX)
    new = {"robot.ino" if f.suffix == ".ino" else f.name: f.read_text() for f in sketch.iterdir() if f.suffix in (".ino", ".h", ".cpp")}
    for f in stage.iterdir():
        if f.is_dir(): shutil.rmtree(f)              # arduino-cli leaves a second copy of the program in build/
        elif f.name not in new: f.unlink()
    for n, t in new.items():
        if not (stage / n).exists() or (stage / n).read_text() != t: (stage / n).write_text(t)
    r = _cli("compile", "--fqbn", fqbn or BOARDS[chip]["fqbn"], "--jobs", str(jobs), "--warnings", "default", "--build-path", str(work / "obj"), "--output-dir", str(out), str(stage))
    log = r.stdout + r.stderr; (sketch.parent / "compile.log").write_text(log)
    if r.returncode: raise RuntimeError("the firmware does not compile:\n" + "\n".join(l for l in log.splitlines() if "error" in l.lower())[:3000])
    fl, ram = re.search(r"uses (\d+) bytes.*?Maximum is (\d+)", log), re.search(r"variables use (\d+) bytes.*?Maximum is (\d+)", log)
    return dict(bin=str(next(out.glob("*.merged.bin"))), flash=int(fl[1]), flash_max=int(fl[2]), ram=int(ram[1]), ram_max=int(ram[2]),
                warnings=sum(str(stage) in l and "warning:" in l for l in log.splitlines()))


def bench():
    """firmware/bench.py, by path: forge/train.py puts forge/ on sys.path, where `import firmware` would find this file."""
    import importlib.util
    sp = importlib.util.spec_from_file_location("bench_machine", ROOT / "firmware" / "bench.py"); mod = importlib.util.module_from_spec(sp); sp.loader.exec_module(mod); return mod.build()


def controller(m: Machine):
    p = ROOT / "machines" / m.name / "build" / "policy.json"
    if not p.exists(): return None
    from . import train
    return train.Controller.load(p)


def main():
    a = argparse.ArgumentParser(); a.add_argument("machine"); a.add_argument("--chip", default=None, choices=BOARDS); a.add_argument("--no-compile", action="store_true"); a.add_argument("--upload", metavar="PORT", help="also write it to the board on this USB port"); o = a.parse_args()
    if o.machine == "bench":
        m = bench(); out = ROOT / ".tmp" / "firmware" / "bench"
    else: m = load(o.machine); out = ROOT / "machines" / m.name / "build" / "firmware"
    if m.meta.get("sketch"):                         # a published robot keeps its author's own program
        chip, c, fqbn = "esp32s2", None, "esp32:esp32:lolin_s2_mini"; d = out / m.name; shutil.copytree(ROOT / "firmware" / m.meta["sketch"], d, dirs_exist_ok=True); print(d)
        kw = dict(fqbn=fqbn, place="esp32s2-" + m.name, libs=["ESP32Servo@3.0.9", "Adafruit SSD1306", "Adafruit GFX Library"])
    else: chip = o.chip or chip_of(m); c = controller(m); kw = {}; fqbn = BOARDS[chip]["fqbn"]
    if m.meta.get("sketch"): pass
    elif "rig" in m.meta:                              # the photo turntable is no robot: it has a program of its own
        from . import rig_firmware as rf
        d = rf.generate(m, out); print(d); fqbn = rf.FQBN; kw = dict(fqbn=fqbn, place=chip + "-rig")
    else: d, pins = generate(m, out, chip, c); print(d); [print(" note:", n) for n in pins["notes"]]
    if c is None and m.meta.get("walks", True): print(" note: no build/policy.json yet, so this build poses but does not walk")
    if o.no_compile: return
    s = compile(d, chip, **kw); s.update(chip=chip, core=CORE, walks=c is not None); (out / "size.json").write_text(json.dumps({**s, "bin": os.path.relpath(s["bin"], out)}, indent=1))
    print(f"{chip}: flash {s['flash'] / 1024:.0f} of {s['flash_max'] / 1024:.0f} KB ({100 * s['flash'] / s['flash_max']:.0f}%), RAM {s['ram'] / 1024:.0f} of {s['ram_max'] / 1024:.0f} KB, {s['warnings']} warnings in our code\n{s['bin']}")
    if o.upload:
        r = _cli("upload", "-p", o.upload, "--fqbn", fqbn, "--input-dir", str(Path(s["bin"]).parent), str(STAGE / kw.get("place", chip) / "robot")); print(r.stdout[-600:] + r.stderr[-600:]); sys.exit(r.returncode)


if __name__ == "__main__": main()
