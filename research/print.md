# Printing: from mesh to plate

Measured 2026-12-22/23 with OrcaSlicer 2.5.4, preset "0.20mm Standard @BBL X1C", unless marked. Nothing here has been through a real printer.

## Use
- `heavy --kind cpu --mem 4 -- uv run python -m forge.plates <machine> [--price USD_PER_KG] [--force]` writes `machines/<machine>/build/print/`: one STL per part as it lies on the bed, plates by colour and material (3MF, G-code), `print.json`. It exits 1 when a part is unsound, too big or not sliced.
- `forge/printcheck.py`: `sound_solid`, `fits_bed`, `min_wall`, `overhang_report`, `best_orientation`. The first three return a dict with `ok`.
- `checks/c4_print.py` tests all of it. `--meshes` leaves out the slicer; machine names limit it to those.

## Mass without slicing
`rules.printed_mass_g` cuts the part in 0.2 mm layers and repeats the slicer's logic: walls solid, 3 floors and 5 roofs solid, the rest sparse, islands under 15 mm2 solid. Four small corrections were fitted to 28 shapes (15 Sesame STLs, 13 plain boxes, tubes and plates) at 4 settings. Compared with Orca:

| 112 comparisons (28 shapes, 4 settings) | error |
| --- | --- |
| median | 0.8 % |
| mean | 1.8 % |
| 9 of 10 are under | 4.1 % |
| worst shape: a 15 mm cone | 11.9 % |
| worst of Sesame's robot parts (bottom cover, frame, L1) | 4.1 % |

- These are the shapes it was fitted on, so expect a little worse on new parts.
- Weak spots: steep cones and narrow infill bands (3 mm wall with 2 loops).
- Mass depends a little on which way is up. `Machine.mass` uses the design pose; `print.json` uses the print pose.
- Orca lays down 2 % (PLA) or 5 % (PETG) less than the drawn volume (`filament_flow_ratio`). Leaving this out gives a constant error.

## Against Sesame's makers
The vendor's 12 STLs through the same steps (`.tmp/print/ses.py`), compared with their README, which asks for support on the top cover only.
- 11 of 12 verdicts agree. Ours asks for support on the cat-ear cover and on none of the ten body and leg parts. The cover without ears was let through: Orca saw nothing floating, the makers still advise support in places.
- Their files total about 103 g at our 3 walls and 15 % infill. They print with 2 walls and 8 to 10 %.
- The rebuilt Sesame in this project (11 parts): 94.9 g, 2 beds, 3.5 h, no support, estimate within 1 % for frame and femurs, 2.5 % for feet, 7 % for the bottom cover.

## Tuck
19 parts on 4 beds (one per colour, and the back shell alone because it needs support): 247.4 g in parts, 258.9 g with brim and support, 9.2 h, $5.18 at $20 per kg. All sound, all fit, no slicer warnings. Thinnest wall 0.94 mm (shell).
These parts were never used to fit the mass formula: median error 1.5 %, worst 5.6 % (neck), sum 245.6 g against Orca's 247.4 g.

## Orbit, the photo turntable
17 parts on 6 beds in 4 colours: 714.4 g in parts, 722.5 g with brim, 14.5 h, $14.45. No support. Two colours need two beds each. Mass formula on these new parts: median error 2.0 %, worst 4.3 %.

## Judgements, not measurements
- Filament price: 20 USD per kg.
- The weights in `best_orientation` (overhang, height, small foot) were set so that Sesame's parts land the way its makers show or describe.
- `min_wall` fails under 0.83 mm (two lines). It is a note in `print.json`, not a failure: Sesame's own frame measures 0.82.

## Traps
- Sesame's L3, L4 and top-cover STLs hold small inverted shells (closed bubbles). They are voids, not second bodies. `Top-Cover-Enclosed` is not watertight.
- `overhang_report` counts bridged pocket roofs as overhang. `needs_support` comes from Orca's floating and cantilever warnings instead.
- With support switched on, Orca's "part minus support" weight is too low (femurs lost 10 %, the cat cover 20 %). `forge.plates` takes the weight from a slice without support, and gives parts that need support a plate of their own.
- A failed slice is never kept as a result; only good ones are cached in `print.json`.
- Orca's per-part result has no time. `hours` of a part is its plate's time shared by weight.
- On macOS Orca writes warnings only to its log, and it still exits 0.
- X1C cannot print in the 18 x 28 mm front-left corner; long bars are turned to avoid it.
