"""C2 for the other looks of the walking robot: the full fit proof, a sound solid and room on the bed for every printed part.
The tortoise has its own check (c2_tuck.py). `uv run python checks/c2_looks.py [look ...]`"""
import json, sys, time; from concurrent.futures import ProcessPoolExecutor; sys.path.insert(0, ".")
LOOKS = ["cat", "dog", "bear", "frog", "robot"]


def one(look):
    from forge.families import walker as W
    from forge.fit import Fit
    from forge.printcheck import sound_solid, fits_bed
    t = time.time(); m = W.build(W.WalkerSpec(name="look_" + look, title=look, skin=look)); r = Fit(m).all()
    r["print"] = [i.name for i in m.printed if not (sound_solid(m.mesh(i))["ok"] and fits_bed(m.mesh(i), up=i.print_up or (0, 0, 1))["ok"])]
    return look, {k: v for k, v in r.items() if isinstance(v, list) and v}, f"{r['poses_tested']} poses, {r['items']} pieces, {m.total_mass():.0f} g, {time.time() - t:.0f} s"


if __name__ == "__main__":
    bad = 0
    with ProcessPoolExecutor(3) as pool:
        for look, found, note in pool.map(one, sys.argv[1:] or LOOKS):
            bad += bool(found); print(f"{'FAIL' if found else 'PASS'}  {look}: {note}" + (" " + json.dumps(found, default=str)[:1500] if found else ""), flush=True)
    print("every look fits" if not bad else f"{bad} looks do not fit"); sys.exit(bool(bad))
