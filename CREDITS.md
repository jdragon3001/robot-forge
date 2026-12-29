# Credits

| What | Where | Author and source | Licence |
| --- | --- | --- | --- |
| Sesame robot: CAD, firmware, motion sequences | `firmware/sesame/` (unchanged copy); `machines/sesame/build/` (meshes, print files, simulation and pictures made from the published CAD) | [dorianborian/sesame-robot](https://github.com/dorianborian/sesame-robot), commit fe4a1aa | Apache-2.0, `firmware/sesame/LICENSE` |
| Joint directions and hip limits of Sesame | `machines/sesame/facts.json` | [lukehollis/sesame-ml](https://github.com/lukehollis/sesame-ml), commit a3910f6 | Apache-2.0 |
| MuJoCo, the physics in the browser | `app/dist/assets/mujoco-*.wasm` and the script beside it | Google DeepMind, [mujoco](https://github.com/google-deepmind/mujoco) 4.2 | Apache-2.0, same text as `firmware/sesame/LICENSE` |
| three.js | `app/dist/assets/index-*.js` | [three.js authors](https://github.com/mrdoob/three.js) | MIT, `licenses/three-MIT.txt` |
| three-mesh-bvh | `app/dist/assets/index-*.js` | [Garrett Johnson](https://github.com/gkjohnson/three-mesh-bvh) | MIT, `licenses/three-mesh-bvh-MIT.txt` |
| Archivo, the app's typeface | `app/dist/assets/archivo-*.woff2`, inside the PDF guides | [The Archivo Project Authors](https://github.com/Omnibus-Type/Archivo) | SIL OFL 1.1, `licenses/Archivo-OFL.txt` |
| Geist, the captions' typeface | `film/fonts/` | [The Geist Project Authors](https://github.com/vercel/geist-font) | SIL OFL 1.1, `licenses/Geist-OFL.txt` |

**Changes to Sesame.** The firmware files are unchanged. In `machines/sesame/build/firmware/sesame/` they lie beside our own files (`sesame.ino`, `brain.h` and others). The printed parts were turned to lie on the print bed and saved again as meshes; longer screws, a fuse and wire routes were added to the parts list and guide.

**Made here.** The shapes of the bought parts are drawn by `forge/partslib.py` from published sizes; no shop's model or photo is in this repository. The guides' pictures are renders from the app. The film's sound is made by `film/sound.py`. The owl that Orbit photographs is made by `machines/rig/testobject.py`. Sizes, prices and links in `parts/` are facts read from the pages named in each file.

`forge/vendor.sh` downloads the two Sesame projects when a check or a rebuild needs their originals. Python and Node packages are fetched by `uv` and `npm` and keep their own licences.
