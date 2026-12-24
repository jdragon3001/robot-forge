"""C9: a fresh reader with only the printed guide must be able to list every step in a possible order, with no part or screw missing.
The reader is a new Claude session without tools, files or memory. Its list is compared with the design by plain code.
Two spoiled copies of each guide (a part taken out of its step; two steps swapped) must be noticed, or the reader proves nothing.
  .venv/bin/python checks/c9_guide.py [machine ...]"""
import collections, concurrent.futures as cf, html, json, re, shutil, subprocess, sys, tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from forge.assembly import load, Screw
from forge import guide

ASK = """You are about to build this machine for the first time. You have never seen it and have only the guide below, the parts it lists and the printed parts it lists.
Work through it step by step in your head as a careful beginner. Fill in the form:
- steps: every numbered build step in the guide's order. For each: 'screws' = how many of each size that step uses (sizes as printed, e.g. M2x8), and 'parts' = the parts the step fits, in the guide's own words.
- ledger: go through the printing list line by line (leave out the fit gauge). For every printed part, its name exactly as printed there, and 'step' = the number of the step that puts it on the machine. Use 0 when no step does; do not guess one from the part's name.
- blockers: anything that would really stop you: a step that needs something fitted only in a later step, a part the printing or buying list has and no step ever fits, a part or screw a step needs and no list has. Leave it empty when there is none. Do not list matters of taste, and do not list spare parts from packs.
- unclear: things a beginner would have to guess."""
SCHEMA = {"type": "object", "required": ["steps", "ledger", "blockers", "unclear"], "properties": {
    "steps": {"type": "array", "items": {"type": "object", "required": ["n", "screws", "parts"], "properties": {"n": {"type": "integer"}, "parts": {"type": "array", "items": {"type": "string"}},
              "screws": {"type": "array", "items": {"type": "object", "required": ["size", "qty"], "properties": {"size": {"type": "string"}, "qty": {"type": "integer"}}}}}}},
    "ledger": {"type": "array", "items": {"type": "object", "required": ["part", "step"], "properties": {"part": {"type": "string"}, "step": {"type": "integer"}}}},
    "blockers": {"type": "array", "items": {"type": "object", "required": ["step", "what"], "properties": {"step": {"type": "integer"}, "what": {"type": "string"}}}},
    "unclear": {"type": "array", "items": {"type": "string"}}}}


def words(page):
    t = re.sub(r"<(script|style|svg).*?</\1>", "", page, flags=re.S); t = re.sub(r"</(tr|p|li|h1|h2|h3|div|table)>", "\n", t); t = re.sub(r"</t[dh]>", " | ", t)
    return re.sub(r"\n\s*\n+", "\n", html.unescape(re.sub(r"<[^>]+>", "", t)))


def read(text):
    exe = shutil.which("claude") or str(Path.home() / ".local/bin/claude")
    with tempfile.TemporaryDirectory() as tmp:
        r = subprocess.run([exe, "-p", "--model", "sonnet", "--tools", "", "--strict-mcp-config", "--setting-sources", "", "--disable-slash-commands", "--no-session-persistence", "--output-format", "json",
                            "--json-schema", json.dumps(SCHEMA), "--system-prompt", ASK], input=text, capture_output=True, text=True, timeout=420, cwd=tmp)
    if r.returncode: raise RuntimeError((r.stderr or r.stdout)[-300:])
    d = json.loads(r.stdout); d = d[-1] if isinstance(d, list) else d
    return d.get("structured_output") or json.loads(d["result"])


def spoil(page, m):
    """(page with one printed part gone from its step, its name), (page with two dependent steps swapped, their numbers)"""
    cut = re.split(r'(?=<div class="step">)', page); k = [i for i, c in enumerate(cut) if c.startswith('<div class="step">')]
    low = {s.n: words("".join(c for c in cut if f'<div class="n">{s.n}<' in c)).lower() for s in m.steps}
    talk = lambda i: sum(guide.pretty(i.name) in t for n, t in low.items() if n != i.step)                 # the part other steps talk about least: its absence is a fair test
    big = min((i for i in m.printed if i.step > m.steps[2].n), key=lambda i: (talk(i), -m.mass(i)))
    name = guide.pretty(big.name); a = list(cut); i = next(i for i in k if f'<div class="n">{big.step}<' in a[i])
    a[i] = re.sub(rf"<li>{re.escape(name)} \(printed\)</li>", "", a[i]); a[i] = re.sub(rf"<li>(?:(?!</li>).)*{re.escape(name)}(?:(?!</li>).)*</li>", "", a[i]); a[i] = re.sub(r"<h3>.*?</h3>(?:<p>.*?</p>)+", "<h3>Check your work</h3><p>Look at everything you have built so far.</p>", a[i], count=1, flags=re.S)
    for j in k: a[j] = re.sub(rf"[^<>]*\b{re.escape(name)}\b[^<>]*", "", a[j])     # no step may still name it, or a reader may fairly assume it is fitted there
    b = list(cut); x, y = k[2], k[-2]; b[x], b[y] = b[y], b[x]; num = lambda c, n: re.sub(r'(<div class="n">)\d+', rf"\g<1>{n}", c, count=1)
    sx, sy = (re.search(r'class="n">(\d+)', cut[j])[1] for j in (x, y)); b[x], b[y] = num(b[x], sx), num(b[y], sy)
    return ("".join(a), name), ("".join(b), (int(sx), int(sy)))


def main(names):
    bad = 0
    for n in names:
        m = load(n); out, gb = guide.write(m); page = (out / "index.html").read_text(); (pa, gone), (pb, sw) = spoil(page, m)
        with cf.ThreadPoolExecutor(3) as ex: good, a, b = ex.map(read, map(words, (page, pa, pb)))
        want = collections.defaultdict(collections.Counter)
        for i in m.items:
            if isinstance(i, Screw): want[i.step][i.size.lower()] += 1
        got = {s["n"]: collections.Counter({x["size"].lower().replace(" ", ""): x["qty"] for x in s["screws"] if x["qty"]}) for s in good["steps"]}
        ok = lambda c, t: print(("ok   " if c else "FAIL ") + f"{n}: {t}", flush=True) or (not c)
        app = json.loads((ROOT / f"machines/{n}/build/machine.json").read_text())["steps"]; stale = [x.n for x, y in zip(m.steps, app) if (x.n, x.title, x.text) != (y["n"], y["title"], y["text"])]
        bad += ok(not stale and len(app) == len(m.steps), f"the app shows the same words as the guide {stale or ''}")
        bad += ok(not gb, f"the design's own guide test {gb or ''}")
        bad += ok([s["n"] for s in good["steps"]] == [s.n for s in m.steps], f"all {len(m.steps)} steps read, in order")
        diff = {k: (dict(want[k]), dict(got.get(k, {}))) for k in {*want, *got} if want[k] != got.get(k, collections.Counter())}
        bad += ok(not diff, f"{sum(map(lambda c: sum(c.values()), want.values()))} screws found, each in its step {diff or ''}")
        bad += ok(not good["blockers"], "nothing stops the build " + "; ".join(f"step {x['step']}: {x['what']}" for x in good["blockers"])[:900])
        low = lambda r: " ".join(x["what"] for x in r["blockers"]).lower()
        led = lambda r: {x["part"].lower().strip(): x["step"] for x in r["ledger"]}; lg, la = led(good), led(a)
        # the guide may print one line for several equal parts, so its own printing list decides the names
        lines = {w.split(" |")[0].strip().lower() for w in words(page).split("What to print")[1].split("\n") if re.search(r"\| [\d.]+ g", w)} - {"fit gauge (print first)"}
        lost = sorted(x for x in lines if not lg.get(x)); bad += ok(not lost, f"all {len(lines)} lines of the printing list are fitted by a step {lost or ''}")
        bad += ok(gone.lower() in low(a) or la.get(gone.lower()) == 0, f"notices that '{gone}' is never fitted")
        bad += ok(len(b["blockers"]) > 0, f"notices that steps {sw[0]} and {sw[1]} are swapped")
        for u in good["unclear"]: print(f"note  {n}: {u[:260]}")
        (ROOT / "out/checks").mkdir(parents=True, exist_ok=True); (ROOT / f"out/checks/c9_{n}.json").write_text(json.dumps(good, indent=1))
    print(f"{bad} failed" if bad else "a fresh reader can build " + ", ".join(names)); return bad


if __name__ == "__main__": sys.exit(bool(main(sys.argv[1:] or [n for n in ("sesame", "tuck", "rig") if (ROOT / "machines" / n / "design.py").exists()])))
