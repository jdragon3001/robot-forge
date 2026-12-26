"""Spot Mini: the dog family as it is."""
from forge.families.dog import DogSpec, build as _build

SPEC = DogSpec()


def build(**change): return _build(SPEC, **change)
