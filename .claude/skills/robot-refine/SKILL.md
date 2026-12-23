---
name: robot-refine
description: Improve a machine that already exists in this project - make it cuter, cheaper, sturdier, quicker to print or easier to build, or fix a failed check - without breaking what already passes. Use when someone reacts to a robot ("the head is too small", "too expensive", "it trips", "that screw is impossible").
---
# Refine a machine

All commands run in the project folder. Anything longer than 20 seconds goes through the shared queue of this computer: `../../plans/tools/heavy --kind quick -- <command>`.

1. **Hear the feeling, find the cause.** "Looks cheap" is a shape, colour or gap you can point at. Look at it in the app (`uv run python app/server.py --open`)
   or at the pictures in `build/guide/`; if there are none, `uv run python -m film.stills <name>` makes them. Watch the walk if the machine walks. Name one cause.
2. **Save the before.** `mkdir -p .tmp/before`, then copy there: `spec.json` (or `design.py`), `build/report.json`, `build/machine.json`, `build/machine.glb`.
   Then take four views with a fixed camera: `node app/test/views.mjs <name> .tmp/before/views.png`.
3. **Change the source, once.** If `machines/<name>/spec.json` exists, change the numbers there; otherwise in `design.py`. The import in `design.py` names the
   family; `forge/families/<family>.py` lists each field with its range and meaning. Look in `layout()` too: some sizes are limited more tightly for a screen head.
   If no field does it: a shape that only this machine needs goes in its own `design.py` (see `machines/grumbles/design.py`: it calls the family's build, then changes the solids and works
   out weight, size and tip force again). A shape others could want becomes a field in the family, with today's value as its default, so other machines stay the same.
   One wish a round, shape before colour, so you know what did it. A reaction with three wishes is three rounds.
4. **Check what the change can touch**, each as `uv run python -m forge.<check> <name>`:
   | You changed | Run |
   |---|---|
   | any shape | `fit`, then `plates` (soundness, thin walls, bed, slicing) |
   | height, head or base of a lamp robot | also `push_to_tip_n` in `build/machine.json` after `export`: at least 0.5 |
   | weight, leg length, feet of a walker | the walk too: `train`, then `power` |
   | a part or supply | `bom`, `power`, `fit` |
   | a step or screw | `fit`, `guide` |
   | colour, title or blurb | nothing here. `color_head` paints the head front and its back plate, `color_column` the neck column, `color_base` the foot, `color_accent` the small marks |

   For a machine that does not walk, `power` ends with ok false: read `ok_converter` and `ok_battery`.
   While you try things run only the row you need. Once, at the end, if it has a `spec.json`: `uv run python -m forge.make --again <name>`. It repeats all of these, refuses numbers out of range and remakes model, checks, print files, simulation, guide and
   report. It does not remake the walk. What it leaves behind, and you must do if the look changed:
   `uv run python -m film.stills <name>` (step pictures, about 5 minutes), `uv run python -m forge.guide <name> --pdf`, `node app/test/thumbs.mjs <name>` (picture in the list),
   `uv run python -m forge.firmware <name>` (if joints or eyes changed), and by hand the description in `brief.json`.
5. **Compare before and after side by side**: `node app/test/views.mjs <name> .tmp/before/views_after.png`, then look at both pictures. Keep the change only if it is better at what was asked and no check got worse.
   Otherwise copy the saved source back, run `--again`, and say so.
6. **Two failed tries at one approach: switch approach.**

| Wish | Try first |
|---|---|
| cuter | walker: bigger head, lower eyes, shorter thicker legs, rounder shell; lamp: lower height (lowest 92), larger `head_h` (a head with a screen stops at 56 x 52 inside, whatever you ask), round ears; both: one accent colour, slower blinks |
| less cat, more owl | no pointed ears: `ears` none and tufts that lean outward; a wide round body, a light face on a dark body, `mouth` beak |
| cheaper | see `share` in the rows in `build/bom.json`, largest first; fewer servos beats cheaper servos |
| steadier | lower and centre the battery, wider feet, slower gait, retrain |
| faster to print | `build/print/print.json`: remove supports by turning the part, fewer walls only where nothing screws in |
| easier to build | join steps that share a tool, one screw length, screws all reachable from one side |

Report: what changed, the number before and after, what it cost elsewhere.
