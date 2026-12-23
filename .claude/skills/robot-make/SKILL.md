---
name: robot-make
description: Turn a rough idea ("a cat robot that naps on my desk", "a turntable for photos") into a machine someone can order and build - real parts with links, printable files, wiring, screws, firmware, a guide, and a simulation of that exact machine. Use for any request to design, draft or prototype a small robot or motorised gadget in this project.
---
# Make a machine from an idea

The outcome is a folder a stranger could buy, print and build from. A picture or a plausible parts list is not that.

## 1. Find the one thing it must do
Write one sentence: who uses it, what it does, what makes someone smile. Write 3-6 numbers with how each is tested (budget, size,
speed, run time, load). Guess what is missing, say what you guessed, go on.

## 2. Pick the body
| Idea | Family | |
|---|---|---|
| animal, pet, anything that walks on four legs | `walker` | walks in simulation |
| lamp, head, camera or sign that looks around | `lamp` | two axes, no walking |
| turns an object; photos of an object | `turntable` | |
Anything else (wheels, arms, two legs, flying): say plainly that no proven family fits. Offer the nearest one, or draft
`machines/<name>/design.py` by hand from the pattern in `machines/toy/design.py`, and label it unproven until every check below passes.

## 3. Run it
    uv run python -m forge.make "<the sentence, with the numbers>"
It fills the family's spec, builds, checks, repairs up to 6 rounds, trains the walk and writes `machines/<name>/build/`.
On a busy Mac put `../../plans/tools/heavy --kind cpu --mem 4 --` in front.

## 4. Read the report before you speak
`machines/<name>/build/report.json`. Never call it buildable unless all of these are true there:
| Check | Alone |
|---|---|
| nothing collides through the full motion, every screw can be reached, order is possible | `python -m forge.fit <name>` |
| every print is sound and fits the bed | `python -m forge.printcheck <name>` |
| each converter and the battery carry 1.25 x every motor stalled; motors average under 60% | `python -m forge.power <name>` |
| price per robot and price at the till (packs!) | `python -m forge.bom <name>` |
| walks 1 m in at least 90 of 100 random worlds | `build/walk.json` |
| guide has every step and screw | `python -m forge.guide <name>` |
Then LOOK: open the guide and the 3D view. Does it look like the idea? Is it lovely? If not, go to `robot-refine`.

## 5. Hand over
Say: what it is, price per robot and at the till, print hours, what is proven and by which kind of proof (simulated, sliced, computed), what
only a real build can prove (servo quality, print fit, battery sag). Give the path to the guide and how to drive it.

## Traps
- Cheap servos vary: ears, horns and hole spacing differ by up to 2 mm. Print the gauge first.
- Drop a part only in the design, never in the parts list: the list is computed from the design.
- Never make a check easier to get a pass. Change the machine.
- Nothing here buys, orders or prints. The person does.
