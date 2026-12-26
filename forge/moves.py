"""A building step in single actions, for someone who has never held a wire.

A move is a dict: do (one action), and where it helps tool, right (how it looks when it is right), test, fail (what to do when
the test fails), care (what can hurt you or the robot), parts (names, * allowed) and wires ([cable, core or None]) to light up.
The words for a wire come from its record in Machine.wires, so what the reader is told is what the checks looked at."""
from __future__ import annotations
import fnmatch, re
from .assembly import Machine

PULL = "Pull gently at the wire. It must stay."
END = {  # how a wire end is fixed: action, tool, how it looks when right, what to do when it does not hold
    "servo plug": ("push its plug onto {to}", "your fingers", "All three pins are inside the plug. The brown wire is on the side marked GND, the orange wire on the side marked PWM.", "Turned round it does no harm, but the motor stays still. Pull it off by the plug, turn it and push it on again."),
    "jumper": ("push its socket onto {to}", "your fingers, or tweezers", "The black socket sits all the way down on the pin and no metal shows.", "Pull it off by the black socket, never by the wire, and count the pins again."),
    "bare end, 11 mm": ("lift the orange lever over {to}, push the bare end in as far as it goes, and press the lever down flat", "your fingers", "Through the clear side you see the copper reach the back. No copper shows outside.", "Lift the lever, pull the wire out, twist the copper tight and put it in again."),
    "motor plug": ("push its white plug into {to}", "your fingers", "It fits only one way round and clicks.", "Do not force it. Turn it round."),
    "bare end, 6 mm": ("loosen {to}, push the bare end into the hole beside it, and turn the screw tight", "small flat screwdriver", "The screw presses on copper, not on rubber. No loose hair of copper sticks out.", "Loosen the screw, twist the copper tight and put it in again."),
    "XT30 plug": ("push the two yellow plugs together", "your fingers", "They fit only one way round and close without a gap.", "Do not force it: turn one of them over."),
    "XH plug": ("push the two white plugs together", "your fingers", "They fit only one way round.", "Do not force it: turn one of them over."),
    "solder": ("solder it to {to}", "soldering iron, solder", "The solder is shiny and has run round the wire like a small hill, not a ball.", "Heat it again for two seconds and add a little solder."),
    "screwed": ("loosen the screw at {to}, put the bare end under it, and turn the screw tight", "small flat screwdriver", "The screw presses on copper, not on rubber.", "Loosen the screw, twist the copper tight and put it in again."),
}


def move(do, **k): return dict(do=do, **k)


def say(m: Machine, pad):
    """'driver.GND 11' in words."""
    if pad in m.meta.get("say", {}): return m.meta["say"][pad]
    from .guide import pretty
    d, _, p = pad.partition("."); return f"{p} on the {pretty(d)}"


def cable(m, name): return next(w for w in m.wires if w.name == name)


def wire(m, name, core=None, end=1, **more):
    """The move that connects one end of a cable, or of one core of it."""
    w = cable(m, name); how = END[w.ends[end]] if w.ends[end] in END else END["solder"]; cs = w.cores if core is None else [w.cores[core]]; c = cs[0]; to = say(m, c["b" if end else "a"])
    what = more.pop("what", None) or (f"the {c['color']} wire" if len(cs) == 1 else f"the {name}"); d = f"{what[0].upper()}{what[1:]}: {how[0].format(to=to)}."
    return dict(do=d, tool=how[1], right=how[2], test=PULL if "bare" in w.ends[end] else None, fail=how[3], wires=[[name, core]], pad=c["b" if end else "a"]) | more


def jumpers(m, name, only=None):
    """Both ends of every core of a jumper cable: two actions for each colour."""
    w = cable(m, name); out = []
    for k, c in enumerate(w.cores):
        if only is not None and k not in only: continue
        a = wire(m, name, k, 0); a["do"] = f"Take {'an' if c['color'][0] in 'aeiou' else 'a'} {c['color']} wire. Push one end onto {say(m, c['a'])}."; b = wire(m, name, k, 1, what=f"the other end of the {c['color']} wire"); out += [a, b]
    return out


def table(m: Machine):
    """Every wire in one list: colour, thickness, length, from, to, how each end is fixed."""
    from .wiring import AWG
    return [dict(cable=w.name, core=k, color=c["color"], awg=c["awg"], mm=round(AWG[c["awg"]][0], 1), length=round(w.length), a=c["a"], b=c["b"], from_=say(m, c["a"]), to=say(m, c["b"]), ends=list(w.ends)) for w in m.wires for k, c in enumerate(w.cores)]


def check(m: Machine):
    """Every wire and every part is put in by some move, and nothing is lit up that does not exist."""
    names = [i.name for i in m.items]; bad = []; wired = set()
    for s in m.steps:
        for v in s.moves:
            for p in v.get("parts", []):
                if not fnmatch.filter(names, p): bad.append(f"step {s.n}: no part {p}")
            for w, k in v.get("wires", []):
                c = next((x for x in m.wires if x.name == w), None)
                if c is None: bad.append(f"step {s.n}: no wire {w}"); continue
                wired |= {(w, j) for j in (range(len(c.cores)) if k is None else [k])}
            if not v.get("do"): bad.append(f"step {s.n}: a move without words")
        if s.moves:
            lit = {n for v in s.moves for p in v.get("parts", []) for n in fnmatch.filter(names, p)}; miss = [i.name for i in m.items if i.step == s.n and i.kind != "screw" and i.name not in lit]
            if miss: bad.append(f"step {s.n}: no action puts in {', '.join(miss)}")
    if any(s.moves for s in m.steps): bad += [f"no action connects {w.name}: {c['color']}" for w in m.wires for k, c in enumerate(w.cores) if (w.name, k) not in wired and w.ends != ("built in", "built in")]
    return bad
