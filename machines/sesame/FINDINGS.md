# What the fit proof says about a robot people have really built

Machine A is Sesame, read from its published STEP. Anything the checker reports is either real, a shortcut in the CAD, or a fault in our checker.
`checks/c2_sesame.py` fails on any finding that is not listed in `findings.json`, or that is larger than the size written there.

## Real, in the original design (not ours to fix)

- **Hips can be driven into the body.** Sesame Studio lets the hips go to 45 degrees past square. There the femur cuts 235 mm3 into the frame and 130 mm3 into the cover, and front and rear legs meet. The firmware itself clamps only to 0-180. We use the range its own moves use: 90-180 or 0-90.
- **The Point move brushes the cover.** It sends R2 to 100 degrees (movement-sequences.h:149), 10 past square. The femur overlaps the cover's rear corner by 39 mm3 there. The other three hips never go past 90.
- **Hub screws grip very little.** An M2.5 x 5 through the femur and horn reaches 1.8 mm into a hip shaft and about 1.2 mm into a knee shaft. The CAD's own M2 x 4 reaches 0.8 mm. The bill of materials already warns that the bag's screws "are usually too short". A 6-8 mm screw is better, so our guide and parts list use 6 mm (about 2.8 and 2.2 mm of reach).
- **Short thread in plastic.** Ear screws have 1.9 mm of thread in the frame, the two perfboard screws 2 mm. Our rule asks for 5 mm where a screw holds a servo and 2.5 mm elsewhere. People build it and it holds; expect stripped holes on rebuilds. The guide warns about over-tightening.
- **The power supply is thin.** All eight servos stalled need about 5.6 A at 5 V (7 A with margin). The battery's maker allows 3 A continuous, the recommended converter gives 3 A, and the battery plug has thin 26 AWG leads. The guide reports crashes on movement on battery power, and the firmware staggers servo commands by 20 ms for this reason. C6 therefore fails for this machine, and should.
- **Pulse range.** The firmware asks for 732-2929 us, but the ESP32Servo library caps pulses at 2500 us (read from its source, not measured). Moves would then be about 12 % smaller than written. C1 runs this case too.

- **Two display screws sit in open bosses.** Plastic holds them on about three quarters of the way round. Turn them gently.
- **Hip pockets have no clearance.** They are drawn line to line for a 22.8 x 12.3 mm servo case. Expect to scrape the pocket.
- **A real MG90S stands deeper.** Many reach 18.4 mm below the ears, 15.8 mm is drawn: they meet the edge of the bottom cover. Measure your servos before you print the cover.
- **A rear leg grazes the frame** by less than 1 mm3 when a rear hip is about 30 degrees from the design pose. We judge it a scrape; not tried on a real one.

## Shortcuts in the published CAD

- **Knee assemblies drawn 1.3 mm too deep.** Every foot group overlaps its horn seat in the femur by 50 mm3. We move the group out along the shaft until it seats.
- **Front feet 0.3 mm off and without horns.** We use the mirrored rear pair's position and horns.
- **Two displays in one place.** The detailed one pokes 1.7 mm into the cover roof; we slide it 1.9 mm down, to where the other sits.
- **SG90 bodies, MG90S in the bill of materials.** The MG90S is about 2.6 mm deeper below its ears. Overlaps with the real size are listed by the check under `mg90s`.
- **No clearance in the servo pockets.** The servo labels (0.1 mm) overlap the pocket walls. Allowed contact.
- Snap barbs, spline teeth, the battery bay's two 0.4 mm lips and pressed-in horns overlap on purpose. Each is allowed by name, with its reason, in `design.py`.
- Not in the STEP, added by us at assumed places: 5 V 3 A converter, perfboard, servo plugs, hub screw size. The converter and the perfboard have no parts record, so the shopping list does not count them.

## Faults in our checker, found here

- **No idea of work done on the bench.** Parts of a leg built apart from the body blocked each other's screws. Fixed: `meta['subassemblies']` in forge/fit.py; a finished group is then slid in as one block.
- **`forge.mjcf` needed a package we do not have** (`fast_simplification`) for any part with a detailed hull. Fixed without it; hulls now use true outer points only.
- **Welding STEP vertices breaks sound meshes.** Where two edges touch, merging makes the solid invalid. Try the raw mesh first.
- **Screw grip was not measured.** Fixed: `Fit.grip()` in forge/fit.py measures how much closed plastic each screw bites into. How far a hub screw reaches into a servo shaft is still checked by hand.
- **Open:** the sweep tests every combination of neighbouring legs, including ones the firmware never commands. For a robot with a fixed set of moves, replaying the moves is the fairer test; `c2_sesame.py` does both.
