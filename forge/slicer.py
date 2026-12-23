"""Slice STLs headlessly with OrcaSlicer 2.5.x and report grams, hours and warnings.

How it works (read from OrcaSlicer v2.5.4 source and tested): the app ships its presets as binary
`resources/profiles/<Vendor>.opc` caches, not JSON. The command line resolves "inherits" by itself, but
only for user presets that live in  <datadir>/user/default/{machine,process,filament}/<name>.json
while the vendor caches lie in       <datadir>/system/.
So each run builds a throw-away datadir with three tiny presets that inherit the stock ones: nothing is
flattened by hand and the owner's own OrcaSlicer settings are never read or written.
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

from . import rules, tools

EXE = Path(tools.find("orca") or "OrcaSlicer-is-not-installed")
PROFILES = next((p for p in (EXE.parent.parent / "Resources/profiles", EXE.parent / "resources/profiles", EXE.parent.parent / "resources/profiles") if p.is_dir()), EXE.parent)   # Mac app, Linux AppImage

PRINTERS = {
    "Bambu X1C": dict(
        machine={"inherits": "Bambu Lab X1 Carbon 0.4 nozzle"},
        process={"inherits": "0.20mm Standard @BBL X1C"},
        filament={"PLA": "Bambu PLA Basic @BBL X1C", "PETG": "Bambu PETG Basic @BBL X1C"}),
    "generic 256": dict(
        machine={"inherits": "MyKlipper 0.4 nozzle", "printable_height": "256",
                 "printable_area": ["0x0", "256x0", "256x256", "0x256"]},
        process={"inherits": "0.20mm Standard @MyKlipper"},
        filament={"PLA": "Generic PLA @System", "PETG": "Generic PETG @System"}),
}


def _datadir(root: Path, printer: str, material: str, process: dict) -> list[Path]:
    system = root / "system"
    system.mkdir(parents=True)
    for vendor in ("BBL", "Custom", "OrcaFilamentLibrary"):
        shutil.copy(PROFILES / f"{vendor}.opc", system)
    p = PRINTERS[printer]
    presets = {
        "machine": {**p["machine"], "printer_settings_id": "rf_machine"},
        "process": {**p["process"], "print_settings_id": "rf_process", **process},
        "filament": {"inherits": p["filament"][material], "filament_settings_id": ["rf_filament"]},
    }
    files = []
    for kind, body in presets.items():
        f = root / "user/default" / kind / f"rf_{kind}.json"
        f.parent.mkdir(parents=True)
        f.write_text(json.dumps({"type": kind, "from": "User", "name": f"rf_{kind}", "version": "2.5.0.0", **body}))
        files.append(f)
    return files


def slice_plate(stls, out_3mf, printer="Bambu X1C", material="PLA", *, walls=rules.WALL_LOOPS,
                infill=rules.INFILL, supports=False, orient=False, overrides=None, timeout=600) -> dict:
    """Arrange `stls` on as few plates as they need, slice, write a sliced 3MF and one G-code per plate.

    ok is True only when every part was sliced and Orca raised no "floating"/"cantilever" style warning.
    grams counts everything extruded (brim, purge, support); part_grams lists the parts alone.
    STLs print in the orientation they are stored in unless orient=True. overrides: Orca process keys.
    """
    stls = [Path(s).resolve() for s in stls]
    out_3mf = Path(out_3mf).resolve()
    out_3mf.parent.mkdir(parents=True, exist_ok=True)
    res = dict(ok=False, grams=0.0, hours=0.0, warnings=[], part_grams=[], plates=0,
               path=None, gcode=[], returncode=None, command="")
    problems = [f"missing file: {s}" for s in stls if not s.is_file()]
    if not stls:
        problems.append("no STL given")
    if not EXE.exists():
        problems.append(f"OrcaSlicer not found: install it, or set RF_ORCA to the program")
    if problems:
        res["warnings"] = problems
        return res
    process = {"wall_loops": str(int(walls)), "sparse_infill_density": f"{infill * 100:g}%",
               "enable_support": "1" if supports else "0"}
    process.update({k: v if isinstance(v, list) else str(v) for k, v in (overrides or {}).items()})

    with tempfile.TemporaryDirectory(prefix="rf_orca_") as tmp:
        tmp = Path(tmp)
        machine, proc, filament = _datadir(tmp / "data", printer, material, process)
        out, log = tmp / "out", tmp / "orca.log"
        cmd = [str(EXE), "--debug", "3", "--logfile", str(log), "--datadir", str(tmp / "data"),
               "--load-settings", f"{machine};{proc}", "--load-filaments", str(filament),
               "--curr-bed-type", "Textured PEI Plate",
               "--arrange", "1", "--allow-rotations", "--orient", "1" if orient else "0",
               "--slice", "0", "--export-statistics", "--outputdir", str(out), "--export-3mf", "out.3mf",
               *map(str, stls)]
        res["command"] = " ".join(f'"{c}"' if re.search(r"[ ;]", c) else c for c in cmd)
        try:
            run = subprocess.run(cmd, capture_output=True, text=True, errors="replace", timeout=timeout, cwd=tmp)   # on Linux it drops result.json where it stands
        except subprocess.TimeoutExpired:
            res["warnings"] = [f"OrcaSlicer ran longer than {timeout} s"]
            return res
        res["returncode"] = run.returncode
        # the log is the only place macOS gets slicing warnings: result.json is Linux only, so nothing reads it
        logged = "".join(f.read_text(errors="replace") for f in tmp.glob("orca*.log"))
        warn = re.findall(r"found (?:NON_)?CRITICAL slicing warnings?: *(.+)", logged)
        if run.returncode:
            warn += [ln.strip() for ln in (run.stdout + "\n" + run.stderr).splitlines()
                     if ln.strip() and "found error, exit" not in ln]
            res["warnings"] = list(dict.fromkeys(warn)) or [f"OrcaSlicer exit code {run.returncode}"]
            return res

        stats = [json.loads(f.read_text()) for f in sorted(out.glob("plate_*.statistics.json"))]
        sliced = [o for s in stats for o in s["objects"]]
        res.update(plates=len(stats),
                   grams=round(sum(s["summary"]["weight"] for s in stats), 2),
                   hours=round(sum(s["summary"]["time"] for s in stats) / 3600, 3),
                   part_grams=[(o["name"], round(o["weight"] - o["support_weight"], 3)) for o in sliced])
        fatal = list(warn)
        if len(sliced) != len(stls):
            fatal.append(f"only {len(sliced)} of {len(stls)} parts were sliced")
        shutil.copy(out / "out.3mf", out_3mf)
        res["path"] = str(out_3mf)
        for g in sorted(out.glob("plate_*.gcode")):
            dst = out_3mf.with_name(f"{out_3mf.stem}_{g.name}")
            shutil.copy(g, dst)
            res["gcode"].append(str(dst))
        res["ok"] = not fatal and bool(sliced)
        res["warnings"] = list(dict.fromkeys(fatal))
        if len(stats) > 1:
            res["warnings"].append(f"needs {len(stats)} plates")
        return res
