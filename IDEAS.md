# Ideas (best first within each group; pick from here after `finished-1`)
## Do first on Tuck, before printing (mechanical review, 23 Dec)
A. Display bar: hollow its middle by 1.5 mm so it touches only the board's edges. It is 2.4 mm thick, so thicken the middle outwards or only 0.9 mm is left (walker.py `face_bar`; the lamp has its own bar in lamp.py). One refit, about 10 min of computing, then slice again
B. Hip against the tray corner: 0.28 mm gap at the end of travel. The gait reaches -46 degrees, so do not limit the hip: take 0.4 mm off the tray corner radius (`z.R`) and measure the tray wall beside the hip servos. Same refit as A
C. Each leg hangs on two M2 screws in the nylon horn arm: about 21 MPa, 42 at double load. Give the hip and knee a second support on the far side, or a metal horn

## The robot
1. Tuck gets up by itself after falling on its back (neck and knees as levers), proven in 100 random falls
2. Shy mode: pulls head and legs in when shoved, peeks out after a few seconds
3. Follows a hand with a $3 distance sensor in the nose
4. Learns your desk: remembers where the edge is from falls and turns away (floor sensors under the chin)
5. Dances to a beat you tap in the app
6. Sleeps, breathes, wakes when picked up (needs a $2 motion sensor)
7. Walks over a pencil: step height that adapts to missed footfalls
8. Two robots that greet each other over ESP-NOW
9. Swappable shells (cat, bear, frog) that click on with no tools
10. A smaller nine-servo version with 5 g servos, priced against Tuck
11. A solar deck that gives five minutes of walking a day
12. Voice: chirps from a $1 speaker, matched to the face
## The forge
13. Photo in: a sketch or picture sets shell shape and colours
14. "Make it cheaper": cost slider that swaps parts and re-runs every check live
15. Show the failed rounds: a film strip of each repair, what broke and what changed
16. Live what-if: drag leg length, see walking, price and print time change
17. Cart export: one file per shop with quantities
18. Tolerance dice: build 200 virtual copies with random print errors and report how many go together
19. Print-farm mode: plates for ten robots
20. A second printer profile (Prusa MK4, A1 mini 180 mm bed) from the same design
21. Assembly time predicted from steps, checked by an agent that "builds" it
22. Break-it test: drop from desk height, stress in the knee horn
23. Carbon-copy importer: any STEP robot in, joints found, walking policy out
24. Other bodies: hexapod, two-legged waddler, snake, crab
25. Arm family: four-joint desk arm that hands you a pen
## The guide and app
26. Guide on a phone beside the bench: next step by tapping, model turns to match
27. Point the phone at the parts: tells which screw is which by length (camera needs the owner)
28. Screws drawn at true size on the printed page as a ruler
29. Faults page: "leg twitches" leads to the exact wire
30. Time-lapse of the robot assembling itself, then standing up and walking off the page
31. Drive two robots at once: race in the simulator
32. Terrain brush: raise bumps, watch it cope
33. Slow motion on every shove, with force arrows and foot contact glow
34. Record your own routine, export as firmware
## Rig and ball
35. Rig scans a broken part and the forge makes the replacement
36. Rig photographs Tuck and compares the real build with the plan
37. Ball machine writes your name with the small ball's path
38. Ball machine catches a dropped ball
39. Rig: measure C8 with the lowest ring at 5 degrees. The setting `RigSpec(low=5, high=61, cove_h=148)` fits (no finding in fit; not measured). A ray test estimates that rings at 5/35/63 see 88% of the owl instead of 82%, and 59% instead of 42% below 20 mm. Photo plan ready: .tmp/rig/sets/low5, job .tmp/rig/w/low5.sh (render, rebuild, measure; about an hour)
40. Rig: a second pass with the object lying down, joined to the first by its own features. The ray test estimates 98% seen, 94% below 20 mm

## From the reviewers, 23 Dec (not done tonight)
- Turntable: the ULN2003 board is 25 x 18 mm on the shop's page and 35 x 32 mm in our record. Measure one before printing the lid.
- Turntable: list one bottle of shot, and the second only for phones over 200 g ($14 less).
- Orders: Tuck needs ten shops, so shipping may cost as much as the electronics. Move the capacitor, the small board, the ties and the battery lead to shops already used.
- Tuck: an inline 10 A fuse and a charger that can be set to 0.45 A belong on the list. A tenth servo costs almost nothing (price break at 10).
- Lamp robots: a `head_round` field (2.8 to 4.6) so that a face can be really round; today every screen head is a soft box.
- Pip gets a body outline and a muzzle of its own; today it is Tuck's frame with other skin (round 2).
- Build: a switch for the parts left over from Tuck if you already built one. The step number in the address. Something to scan on Orbit's plate (round 2).

- A muzzle field for heads (hippo, pig, elephant): today a hippo comes out as a bear on a post (skill test, 23 Dec).
