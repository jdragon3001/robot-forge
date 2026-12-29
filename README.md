# Robot Forge

Type an idea, get a small robot that somebody could build: real parts with prices and links, files for a 3D printer, wiring, the program for its chip, a step-by-step guide, and a simulation of that same machine.

![Tuck, a small printed tortoise robot](out/film_poster.jpg)

There is a one-minute film in [out/film.mp4](out/film.mp4). Seven robots are included: Tuck the tortoise, Pip the bear, Spot Mini the dog, Mochi the shelf pet, Grumbles the owl, Orbit (a turntable that photographs an object from all sides) and Sesame, a robot published by somebody else that serves as the known-good example.

**Nothing here has ever been printed, wired or switched on.** Every claim comes from computing, slicing or simulating. If you build one, print `machines/tuck/build/gauge.stl` first and read the guide's warnings about the battery.

## Start

    ./start.command          # or: python3 app/server.py --open

It needs only Python 3.9 or newer and a current browser. The page opens at http://127.0.0.1:5170 and works without the internet.

- **Look** pulls the robot apart. **Drive** walks it with W, A, S, D in the same physics the checks use. **Build** is the guide. **Wiring** and **Parts** list every wire and part.
- **New idea** makes a robot of your own. It needs [uv](https://docs.astral.sh/uv/), which fetches the Python packages (about 700 MB) the first time. If you have the `claude` command and are signed in, it reads your sentence; without it, plain keywords are used.

Optional programs, found by `uv run python -m forge.tools`:

| Program | Needed for |
| --- | --- |
| [OrcaSlicer](https://github.com/SoftFever/OrcaSlicer) | slicing print plates for a new or changed robot |
| [arduino-cli](https://arduino.github.io/arduino-cli/) | compiling a robot's program and loading it on the board |
| Google Chrome | the tests, the PDF guide and the guide's pictures |
| Blender | only the photo proof of Orbit and the older film maker |

Set `RF_ORCA`, `RF_CHROME`, `RF_BLENDER` and so on when a program lies in an unusual place.

## Test

    ./test.sh

It needs uv, Node, a C compiler (`xcode-select --install` on a Mac) and Google Chrome. It opens no window. `checks/all.sh` runs every check and takes hours; it also wants the optional programs, and `checks/c9_guide.py` and `checks/c10_idea.py` call `claude`.

## How it is laid out

| Folder | What is in it |
| --- | --- |
| `forge/` | the tools: fit proof, power, wiring, printing, simulation, walking, guide. `forge/families/` holds the four kinds of body: walker, dog, lamp, turntable |
| `parts/` | one file for each part you can buy: sizes, price, link, and where each number was read |
| `machines/<name>/` | `design.py` or `spec.json` describes the robot; `build/` holds everything made from it, which the app shows |
| `firmware/` | the program that runs on the robots |
| `app/` | the page (`src/`), its built form (`dist/`) and its server |
| `checks/` | proofs, most with planted faults that must be caught |
| `film/`, `research/` | the film maker; what was read and measured |

After a change in `app/src`: `cd app && npm ci && npm run build`. After a change in a design: `uv run python -m forge.make --again <name>`. Why things are as they are: [DECISIONS.md](DECISIONS.md). What could come next: [IDEAS.md](IDEAS.md).

`machines/sesame/build/cad.pkl` and the 3D scans behind Orbit's proof are not in git. The first is made from Sesame's published CAD when it is needed (a 31 MB download, then one to three minutes). The scans come back with `uv run --with opencv-contrib-python python checks/c8_rebuild.py --full`, which takes about an hour and needs Blender.

## Known limits

- Prices and links were read in December 2026. Many shops refuse automated visits, so look before you order. The first robot costs more than the price shown, because parts come in packs.
- MG90S servos vary between makers. The guide's first step tests yours.
- The pin order of some cheap boards comes from drawings. Trust the names printed on the board.
- Spot Mini takes black or shiny desks for an edge and refuses to walk there. The walking robots should rest after two to four minutes.
- Our check finds real faults in Sesame's published design ([FINDINGS.md](machines/sesame/FINDINGS.md)). They are shown, not changed.
- Sesame's Wi-Fi password, `12345678`, is the public default of that project. Change it. The other robots make their own.
- Developed on a Mac with an M2 Max; the tools also ran on Linux. Windows was never tried.

## Licence

MIT, see [LICENSE](LICENSE). Not everything here is ours: the Sesame robot (`firmware/sesame/`, `machines/sesame/build/`) is Apache-2.0, and the fonts and libraries in the built app keep their own licences. [CREDITS.md](CREDITS.md) lists them. This project has nothing to do with the makers of the parts, or with Boston Dynamics.
