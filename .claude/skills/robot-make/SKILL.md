---
name: robot-make
description: Turn a rough idea ("a cat robot that naps on my desk", "a turntable for photos") into a machine someone can order and build - real parts with links, printable files, wiring, screws, firmware, a guide, and a simulation of that exact machine. Use for any request to design, draft or prototype a small robot or motorised gadget in this project.
---
# Make a machine from an idea

The outcome is a folder a stranger could buy, print and build from. A picture or a plausible parts list is not that.

## 1. Find the one thing it must do
Write one sentence: who uses it, what it does, what makes someone smile. Write 3-6 numbers with how each is tested (budget, size,
speed, run time, load). Always give a dollar limit; it means the parts in one robot, and the tool compares it with that, and the first basket costs two to three times that. Guess what is missing, say what you guessed, go on.

## 2. Pick the body
| Idea | Family | |
|---|---|---|
| animal or pet that walks on four legs | `walker` | walks in simulation; looks: tortoise, cat, dog, bear, frog, robot, all with the full fit check |
| lamp, head, or animal that stays in place and looks around | `lamp` | always a head on a post on a round base; turns and tilts, plugs into the wall, no battery. Fields that make the animal: `ears`, `mouth` (beak makes a bird; with pointy ears an owl), `eyes` (sleepy, round, happy, sharp = grumpy). No field makes a muzzle, a trunk or a body: a hippo, pig or elephant comes out as a bear-like head on a post. Tell the person before you run, or add the shape by hand afterwards (`robot-refine`, as `machines/grumbles/design.py` does) |
| turns an object; photos of an object | `turntable` | |
None of these can see or notice a person. If the wish needs that ("when I look at it"), say so before you run. A `lamp` already looks around by itself and can be steered from a phone; how fast it turns is not a setting.
Anything else (wheels, arms, two legs, flying): say plainly that no proven family fits. Offer the nearest one, or draft
`machines/<name>/design.py` by hand from the pattern in `machines/toy/design.py`, and label it unproven until every check below passes.

## 3. Run it
    uv run python -m forge.make '<the sentence, with the numbers>'
It fills the family's spec, builds, checks, repairs up to 6 rounds, trains the walk, slices the prints and writes `machines/<name>/build/`. To choose the name, write it in the sentence ("... named Bobo"); the folder is in the last line it prints, `machine`.
Single quotes: in double quotes the shell eats `$60`. It takes 1 to 6 minutes without a walk, up to half an hour with one.
Then the firmware: `uv run python -m forge.firmware <name>`.
On a shared computer put `../../plans/tools/heavy --kind cpu --mem 4 --` in front of both (`--kind quick --mem 4` for a lamp or a turntable, which work for about a minute); the wait in line can be long.

## 4. Read the report before you speak
`machines/<name>/build/report.json`. Never call it buildable unless all of these are true there:
| Check | Alone |
|---|---|
| nothing collides through the full motion, every screw can be reached, order is possible | `uv run python -m forge.fit <name>` |
| every print is sound and fits the bed | `uv run python -m forge.plates <name>` |
| each converter and the battery carry 1.25 x every motor stalled; motors use under 60% of their strength, walking or (for a machine that stays put) holding its head | `uv run python -m forge.power <name>` |
| price per robot and price at the till (packs!) | `uv run python -m forge.bom <name>` |
| walkers only: walks 1 m in at least 90 of 100 random worlds | `build/walk.json` |
| guide has every step and screw | `uv run python -m forge.guide <name>` |
Then LOOK. `node app/test/views.mjs <name> <out.png>` takes it from four sides and `node app/test/thumbs.mjs <name>` makes its small picture for the app's list; both start their own server. For the person: `start.command`, then the arrow beside the name.
The guide starts without pictures; `uv run python -m film.stills <name>` draws them (about 5 minutes for a lamp, 20 for a walker, more on a busy computer), then run `forge.guide <name>` again.
Does it look like the idea? Is it lovely? If a field can bring it closer, go to `robot-refine`. If no field can make the shape (a muzzle, wings, a tail on a lamp), add it in `design.py` the way `robot-refine` explains. If you do not, say so to the person in plain words; do not call it the animal they asked for.

## 5. Hand over
Say: what it is, price per robot and at the till, print hours, what is proven and by which kind of proof (simulated, sliced, computed), what
only a real build can prove (servo quality, print fit, battery sag). Give the path to the guide and how to drive it: join the robot's own Wi-Fi with a phone and open http://192.168.4.1.

## Traps
- Cheap servos vary: ears, horns and hole spacing differ by up to 2 mm. Print the gauge first.
- Drop a part only in the design, never in the parts list: the list is computed from the design.
- Never make a check easier to get a pass. Change the machine.
- Nothing here buys, orders or prints. The person does.
