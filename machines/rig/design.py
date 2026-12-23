"""Orbit, machine C: the photogrammetry rig. Everything is in forge/families/turntable.py; this is its spec."""
from forge.families.turntable import RigSpec, build as _build


def build(spec=None): return _build(spec or RigSpec())
