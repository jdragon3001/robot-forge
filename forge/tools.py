"""Where the outside programs live, on macOS and on Linux. An environment variable (RF_BLENDER, RF_ORCA, RF_CHROME...) wins over every guess."""
from __future__ import annotations
import os, shutil, sys
from pathlib import Path

HOME = Path.home(); MAC = sys.platform == "darwin"
ROOT = Path(__file__).resolve().parent.parent
HEAVY = ROOT.parent.parent / "plans/tools/heavy"
SPOTS = {
    "blender": ["/Applications/Blender.app/Contents/MacOS/Blender", HOME / "tools/blender/blender"],
    "orca": ["/Applications/OrcaSlicer.app/Contents/MacOS/OrcaSlicer", HOME / "tools/orca/squashfs-root/AppRun"],
    "chrome": ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", *sorted((HOME / ".cache/ms-playwright").glob("chromium-*/chrome-linux*/chrome"), reverse=True)],
    "arduino-cli": ["/opt/homebrew/bin/arduino-cli", HOME / "tools/arduino/arduino-cli"],
    "qemu-esp": [HOME / "tools/qemu/qemu/bin/qemu-system-xtensa"],   # Espressif's build; forge/hil.py fetches it when missing
    "colmap": [], "uv": [HOME / ".local/bin/uv", "/opt/homebrew/bin/uv"],
}
NAMES = {"orca": ["orca-slicer"], "chrome": ["google-chrome", "chromium"]}


def find(name: str) -> str | None:
    """Full path of a program, or None when it is not on this computer."""
    env = os.environ.get("RF_" + name.upper().replace("-", "_"))
    for c in ([env] if env else []) + [shutil.which(n) for n in NAMES.get(name, [name])] + SPOTS.get(name, []):
        if c and Path(c).is_file(): return str(c)
    return None


def need(name: str) -> str:
    p = find(name)
    if not p: raise FileNotFoundError(f"{name} is not installed (looked on PATH, in RF_{name.upper().replace('-', '_')} and in {', '.join(map(str, SPOTS.get(name, []))) or 'no other place'})")
    return p


if __name__ == "__main__":
    for n in SPOTS: print(f"{n:12} {find(n) or '-'}")
