"""Tuck, the pocket tortoise: the walker family with its own proportions, colours and face."""
from forge.families.walker import WalkerSpec, build as _build

SPEC = WalkerSpec(name="tuck", title="Tuck", blurb="A pocket tortoise that walks, nods, and pulls itself in when it wants a rest.")


def build(**change):
    from dataclasses import replace
    return _build(replace(SPEC, **change))
