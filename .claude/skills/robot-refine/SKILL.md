---
name: robot-refine
description: Improve a machine that already exists in this project - make it cuter, cheaper, sturdier, quicker to print or easier to build, or fix a failed check - without breaking what already passes. Use when someone reacts to a robot ("the head is too small", "too expensive", "it trips", "that screw is impossible").
---
# Refine a machine

1. **Hear the feeling, find the cause.** "Looks cheap" is a shape, colour or gap you can point at. Look at the exploded picture, the standing
   picture and the walk before touching numbers. Name one cause.
2. **Save the before.** Copy `machines/<name>/build/report.json` and the picture to `.tmp/before/`.
3. **Change the source, once.** Spec fields in `machines/<name>/design.py` first (`forge/families/<family>.py` lists each with its range and
   meaning); geometry code only when no field does it. One change a round, so you know what did it.
4. **Check what the change can touch**, then everything once at the end:
   | You changed | Run |
   |---|---|
   | any shape | `forge.fit`, `forge.printcheck` |
   | weight, leg length, feet | the walk too: `python -m forge.train <name>`, then `forge.power` |
   | a part or supply | `forge.bom`, `forge.power`, `forge.fit` |
   | a step or screw | `forge.fit`, `forge.guide` |
5. **Compare before and after side by side**, same camera. Keep the change only if it is better at what was asked and no check got worse.
   Otherwise undo it and say so.
6. **Two failed tries at one approach: switch approach.**

| Wish | Try first |
|---|---|
| cuter | bigger head and eyes, lower eyes, shorter thicker legs, rounder shell, one accent colour; slower blinks |
| cheaper | see `share_usd` rows in `build/bom.json`, largest first; fewer servos beats cheaper servos |
| steadier | lower and centre the battery, wider feet, slower gait, retrain |
| faster to print | `build/plates.json`: remove supports by turning the part, fewer walls only where nothing screws in |
| easier to build | join steps that share a tool, one screw length, screws all reachable from one side |

Report: what changed, the number before and after, what it cost elsewhere.
