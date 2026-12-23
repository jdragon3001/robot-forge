# Decisions

- 2026-12-22: One Python object (`forge/assembly.py`) describes a machine; CAD checks, MuJoCo, firmware, guide, app and film all read it. Reason: sizes and masses cannot drift apart.
- 2026-12-22: Collision = exact overlap volume of true meshes (manifold3d), not bounding boxes or hulls. Reason: printed legs nest inside each other; hulls give false alarms.
- 2026-12-22: Simulator in the browser is MuJoCo's own WASM build (4.2.0), the same engine as the Python checks.
