"""Made by forge.make from spec.json; change the numbers there."""
import json
from pathlib import Path
from forge.families.lamp import LampSpec, build as _build


def build():
    return _build(LampSpec(**json.loads((Path(__file__).parent / "spec.json").read_text())))
