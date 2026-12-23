# The servo model: numbers, sources, confidence

Model: `forge/servo.py`. Proof: `checks/servo_model.py`. Sources were read on 2026-12-22 by an earlier agent and
salvaged from its transcript; nobody here has a servo on a bench. **No number below was measured by us on a real servo.**

## Which servo you simulate
`MG90S` is the datasheet servo. `MG90S.sample()` is one you might really receive: weaker, slower, sloppier, 30% of
them a weak copy. Judge a design on samples.

| Value (MG90S) | Nominal | Sampled range | Where from | Confidence |
|---|---|---|---|---|
| Stall torque, 4.8 V | 1.8 kgf cm (0.177 N m) | genuine 0.75-1.02 x, copy 0.40-0.75 x | [TowerPro](https://towerpro.com.tw/product/mg90s-3/): 1.8 at 4.8 V, 2.2 at 6.6 V (shops say 6.0 V). [Vorpal](https://vorpalrobotics.com/wiki/index.php/Tower_Pro_MG90S_Vs._Clones), after thousands of copies: "less than half the torque". [Arxterra](https://www.arxterra.com/servo-test/): stalled at 148 g on 7-10 cm (the page contradicts itself on the arm), so 1.0-1.5 | nominal good, spread fair |
| Speed, no load, 4.8 V | 0.10 s/60 deg | 0.65-1.05 x | TowerPro. Same-class SG90 measured 0.116 s/60 deg over a 50 deg move ([di Pasquo et al.](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/3X/c/7/c7e5ccd636b4d7b2ecf28627a4bffe8d73721f1b.pdf)) | good |
| Stall current, 5 V | 0.61 A cold, 0.45 A after minutes | x 0.8-1.4 | Follows from torque and speed, not fitted. Reports: [0.70 A measured](https://protosupplies.com/product/servo-motor-micro-mg90s/), 0.45 A measured (Arxterra), 0.36 A at 4.8 V for SG90 ([IMD](https://industrialmonitordirect.com/blogs/knowledgebase/calculating-servo-current-requirements-sg90-specs-measurement)). One vendor blog says 1.5 A: unverified. Size supplies on 0.7 A or more | fair |
| Winding + driver resistance | 8.3 ohm | follows | Derived. Rhoban's identified Mini Pupper servos (MD300, similar class) gave 8.0-13.9 ohm ([BAM](https://github.com/Rhoban/bam)) | fair |
| Rotor + gear inertia at the horn | 5e-4 kg m2 | x 0.5-2.5 | BAM, MD300: 4.1e-4 to 7.0e-4 | fair |
| Load-dependent friction | 0.15 | 0.08-0.25 | BAM, MD300 model m4: 0.22; method in [arXiv 2410.08650](https://arxiv.org/abs/2410.08650) | fair |
| Coulomb friction | 0.018 N m | x 0.5-1.9 | BAM gives 0.005-0.010 plus viscous for MD300; raised for cheap gears | guess |
| Backlash | 1.0 deg | 0.5-3.0 deg | **No published figure found** for MG90S. Judgement | guess |
| Deadband | 0.3 deg each side | 0.1-1.2 deg | 1 us on the MG90S page is about 0.1 deg; cheap datasheets 10 us, about 1 deg. Vorpal: copies are analogue and wider | fair |
| Command timing | 50 Hz frame, then 4 ms | 2-12 ms after the frame | Frame: how hobby PWM works. Rest: judgement, BAM saw 0-3 ms. The walking trainer adds 0-20 ms, so command to action is 2 to about 50 ms | fair |
| Winding -> case -> air | 25 + 33 K/W, 0.5 + 8 J/K | x 0.6-1.6, x 0.7-1.4 | Judgement, checked against two reports below | weak |
| Winding limit | 130 C | - | Class B magnet wire; the real insulation class is unknown | guess |

MG92B: 3.1 kgf cm and 0.13 s/60 deg at 5.0 V (TowerPro), 0.70 A stall at 5 V (derived, not measured), no independent current measurement found.

## The two failures, settled
1. **Free play larger than the set backlash: the model was wrong, and the test too.**
   - Model: "touching" was decided by an exact comparison. A velocity of a few micro-radians per step broke contact,
     contact returned next step, and the horn ratcheted forward: 1343 contact flips in 4 s, 0.29 deg of "play" at zero
     backlash. Now teeth within 1e-4 rad (0.006 deg) count as touching (`CONTACT`). Flips 103, play 0.03 deg.
   - Test: loads were switched on at once, so the horn hit the far tooth with speed and pushed the gears on. That is
     physics, not play. The load is now ramped, as with a dial gauge. The limits (0.1 and 0.2 deg) did not move.
   - MuJoCo's default dry friction is soft and creeps under a steady load. It is now measured by itself. A powered
     servo corrects it; an unpowered robot in the simulator will sag slowly where a real one holds still.
2. **"Passes 130 C at None s": the test was wrong.** It demanded burn-out within 180 s, which no source supports.
   No timed stall test was found. What was measured ([Dewesoft](https://dewesoft.com/blog/servo-motor-comparison-accuracy-efficiency)):
   one MG90S copy died after about 15 min of swinging half its maximum torque; and 9 g housings reached "over 40 C" in an
   hour of swinging 0.083 N m. The check now asks for both: full stall must pass the limit within 15 min, and the housing
   under 0.083 N m must settle at 35-60 C. The unchanged model gives 6 min (5 V; 9 min at 4.8 V; under 2 min at 6 V) and 41 C.
   No thermal number was tuned to get this.

## What it leaves out
Gear wear and stripping (Vorpal: 10-15% of copies arrive with bad gearboxes), copies whose centre drifts 2-90 deg when
warm, the driver chip's own heat limit, brush noise on the supply, and side play of the shaft.

## If you own one servo, measure these first
Backlash (dial gauge at 40 mm), stall current at 5 V, time to 60 C housing at half load. They are the guesses above that matter most.
