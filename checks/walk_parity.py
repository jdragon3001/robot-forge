"""Does the C header do what the Python controller does? Compile policy.h with clang, feed it one recorded run
(sensor noise, pushes, speed and turn changes, heading hold) and compare every joint target.

uv run python checks/walk_parity.py [machine ...]     default: every machine with a build/policy.json
Each policy is also tried with a random network, so the network code is covered when the shipped policy has none."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from forge import train as T  # noqa: E402

MAIN = """#include <stdio.h>
#include "policy.h"
int main(void){walk_state s={0};float in[8],q[WALK_J];
 while(fread(in,4,8,stdin)==8){walk_step(&s,in,in+3,in[6],in[7],q);fwrite(q,4,WALK_J,stdout);}return 0;}
"""


def python_trace(c, steps=700):
    """What the sensors said and what the Python controller asked for, step by step."""
    e = T.WalkEnvBatch(c.xml, c.meta, 1, 4, None, 1.0, c.gait, c.gait_type, c.v_ref)
    asked, rows, out = [], [], []
    apply = e.apply
    e.apply = lambda tgt, a=None: (asked.append(tgt[0].copy()), apply(tgt, a))[1]
    o, _ = e.observe()
    for k in range(steps):
        hold = k >= steps // 2                       # first half: steering by request, second half: heading hold
        e.heading_hold = hold
        vx = c.v_ref * (1.0, 0.5, 0.0, -0.6, 1.3)[k // 50 % 5]
        if hold:
            e.cmd[0] = vx, np.clip(-T.YAW_HOLD * e.head[0], -1, 1)
        else:
            e.cmd[0] = vx, (0, 0.8, -0.8)[k // 70 % 3]
        o[:, -2:] = e.cmd[0, 0] / e.v_ref, e.cmd[0, 1] * 0.5
        rows.append([*o[0, :3], *(o[0, 3:6] / 0.2), vx, np.nan if hold else e.cmd[0, 1]])
        o = e.step(c.act(o))[0]
    e.close()
    return np.array(rows, np.float32), np.array(asked)


def worst(c):
    rows, want = python_trace(c)
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        T.export_c(c, d / "policy.h")
        (d / "main.c").write_text(MAIN)
        subprocess.run(["clang", "-O2", "-Wall", "-Werror", "-Wno-unused-const-variable", "-o", d / "a", d / "main.c", "-lm"], check=True)
        got = subprocess.run([d / "a"], input=rows.tobytes(), capture_output=True, check=True).stdout
    got = np.frombuffer(got, np.float32).reshape(want.shape)
    return float(np.abs(got - want).max()), float(np.ptp(want, 0).max())


def with_random_net(c):
    # Weights are scaled so that the last-action feedback settles; a wilder network is chaotic and
    # magnifies float32 rounding into visible differences, which says nothing about the code.
    J, r = len(c.meta["joints"]), np.random.default_rng(0)
    net = [(r.normal(size=s) * 0.8 / np.sqrt(s[0]), r.normal(size=s[1]) * 0.1) for s in ((10 + J, 64), (64, 64), (64, J))]
    return T.Controller(c.xml, c.meta, c.gait, c.gait_type, c.v_ref, net, np.zeros(10 + J), np.ones(10 + J), c.heading_hold)


if __name__ == "__main__":
    paths = [Path(a) if a.endswith(".json") else ROOT / "machines" / a / "build/policy.json" for a in sys.argv[1:]] or sorted(ROOT.glob("machines/*/build/policy.json"))
    if not paths:
        sys.exit("no machine has a policy.json yet")
    bad = 0
    for p in paths:
        c = T.Controller.load(p)
        shipped = p.with_name("policy.h")
        fresh = p.with_name("policy.check.h")
        T.export_c(c, fresh)
        same = shipped.exists() and shipped.read_text() == fresh.read_text()
        fresh.unlink()
        for what, k in (("as shipped", c), ("random network", with_random_net(c))):
            e, span = worst(k)
            bad += e >= 1e-3
            print(f"{'PASS' if e < 1e-3 else 'FAIL'}  {p.parent.parent.name} {what}: largest joint error {e:.1e} rad over 14 s (joints move up to {span:.2f} rad)")
        bad += not same
        print(f"{'PASS' if same else 'FAIL'}  {p.parent.parent.name} policy.h is the header of this policy.json")
    sys.exit(bool(bad))
