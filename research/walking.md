# Walking: how a gait is made, what it proves, what it does not
Everything below was measured in our simulator unless it says otherwise. No robot has walked on a real floor yet.

## One command
`.venv/bin/python -m forge.train <machine> [--minutes N] [--gaits trot,walk] [--ppo] [--keep policy.json] [--slice M]`
- Reads `build/robot.xml`, `robot.json`. Writes `policy.json`, `policy.h` (what the robot runs), `walk.json` (100 judged runs), `walk.npz`, `shove.npz` (for film and app).
- `--slice M` stops after M minutes with code 75; the same command carries on. `checks/walk_train.sh` does that through the shared queue.
- `--keep P` starts the search at an old gait and keeps the old one unless a new one beats it. `--minutes 0` only judges it on the robot as it is now.

## How it works
1. **The gait is 12 numbers**: step rate, share of time on the floor, sweep and lift for front and rear, offsets, timing. Which joint sweeps, which lifts, and their signs are found from the model.
2. **CMA-ES** (a search that keeps the best half and moves towards it) tries 20 gaits a round, each on 6 random robots for 4 s. Half the score is the worst third of the robots.
   The score asks for speed and takes off for falling, drift, sliding feet, motor load, a rocking body, and feet that do not lift clear.
3. **Judging** uses other seeds than learning and choosing: 100 new random robots walk 1 m. The same seed gives the same robots on every computer.
4. Optional **PPO** adds a small network of corrections, at most 0.3 rad a joint.

Every judged run draws at random: friction 0.4-1.1, link weights +-15%, 5% less to 15% more body weight, centre of mass +-5 mm, floor tilt 0-4 deg in any direction, extra delay 0-20 ms
on top of the servo's own 2-32 ms, supply 0.94-1.04 of 5 V, horn angles +-2 deg, sensor tilt and noise, sideways shoves about every 3 s, and servos from `ServoParams.sample`
(75-102% of the data sheet; 30% of robots get counterfeits at 40-75%).

## Results
| | Sesame | Tuck |
|---|---|---|
| walks 1 m without falling | 100 of 100 (95% range 96.3-100%) | 100 of 100 (96.3-100%), then 600 of 600 over six fresh seeds in C5 and C6 (99.4-100%) |
| speed, mean sideways drift | 100 mm/s, 109 mm | 93-95 mm/s, 74-100 mm (95% of runs under 173-255 mm) |
| foot lift front / rear | 28 / 14 mm | 24 / 11 mm |
| body rocks / bobs | 3.7 deg / 1.3 mm | 3.2 deg / 0.9 mm |
| asked to turn 0.8 rad/s left, right | 0.47, 0.50 | 0.50, 0.49 |
| 0.3 m/s sideways shove | stays up | stays up |
| hardest motor, share of its own stall | not run | 49% (limit 60%); single worst motor of all runs 77% |

Both are trots with real steps. Turning reaches about 60% of the rate asked for. Backwards and half speed work. Stopping is built in (feet stay down at zero speed) but was not measured by itself.
**The shipped Tuck gait is Sesame's, unchanged.** Wall time: Sesame took 20 min of computing on the crowded laptop (16 rounds); Tuck 4 min of judging and no training.

## The real foot (Tuck)
`robot.xml` stands on 8 mm rubber balls. The built foot is a flat 8 mm rubber disc in a wider printed foot. Bend the knee past about 19 deg and the plastic edge is lower than the pad (measured on the CAD: 0.6 mm at 24 deg, 1.3 mm at 30, 3.2 mm at 46).
The shipped gait bends the front knees that far, so **56% of the robot's weight rides on bare plastic, both front feet entirely**. The runs in the tables above used the ball. `forge/feet.py` now builds the real foot, and C5 and C6 use it.

| foot and gait | walks 1 m | speed | sideways drift, mean / 95% | body rocks |
|---|---|---|---|---|
| **real foot, shipped gait (the official C5)** | **100 of 100 (96.3-100%)** | 89 mm/s | 150 / 459 mm | 3.2 deg |
| rubber strip round the edge, shipped gait | 100 of 100 (96.3-100%) | 94 mm/s | 92 / 241 mm | 3.0 deg |
| real foot, spare gait with straighter front knees | 100 of 100 (96.3-100%) | 85 mm/s | 99 / 279 mm | 1.8 deg |

- So it walks as built, but wanders more. A strip is not needed to walk. The spare gait (`machines/tuck/gaits/rubber_down.json`) puts 94% of the weight on rubber without any new part; it is the better next step, and needs C5, C6 and C7 again.
- Plastic friction is 0.3 against rubber's 0.8, and both are scaled together at random (plastic 0.15-0.41). Source: dry printed PLA, static, 0.2-0.3 ([tribology.rs, 2024](https://tribology.rs/journals/2024/2024-1/9-1546.pdf), read as a search extract, not the full paper; its counter-surface may not be a floor). Other papers give 0.37-0.75, which is kinder. With plastic at 0.2, the low end of that source: 47 of 48 arrive, drift 201 mm mean.
- The first row used its own seed; the other two share one seed. The strip is modelled as grip only, without its thickness.

## Weight, load and heat (Tuck)
Three times the weight read only 46% of stall. Is the number hiding something? Measured, 16 random robots a row:

| weight | all 9 motors | 8 leg motors | knee, foot down | hardest motor | arrive | fell | body on floor | knee within 10% of stall |
|---|---|---|---|---|---|---|---|---|
| 1x | 32% | 35% | 26% | 48% | 100% | 0 | 0 | 1% of the time |
| 1.5x | 36% | 38% | 30% | 51% | 100% | 0 | 0 | 1% |
| 2x | 40% | 43% | 36% | 58% | 94% | 0 | 0 | 2% |
| 3x | 46% | 49% | 43% | 66% | 81% | 0 | 0 | 4% |
| 4x | 50% | 53% | 46% | 74% | 56% | 0 | 0 | 9% |

- **The fault really was mild.** No robot fell, sat down or was clipped. Those who do not arrive are slow. The foot is only 17 mm out from the knee axis, so a front knee needs 0.042 N m at 1x and 0.084 at 2x, 24% and 48% of net stall, and it rests half the time.
- **The load agrees with statics.** Standing on ice the front knee reads 8, 16, 24, 32% at 1-4x, inside the hand-worked band each time. While walking, a loaded knee goes from 21% to 34% at 2x (data-sheet servos); by hand 17% and 33%.
- **But the average was watered down** by the resting neck and by hips that carry no weight. C6 now judges the hardest-working motor of each robot. Its planted fault, twice the weight on quarter-strength motors, was worked out by hand first (75%).
- **A standing knee on a grippy floor reads about 3%** at any weight: the feet push outward and the floor carries the load. Real servos hunt and creep, so do not promise that.

**How long may Tuck walk?** Walking on without a rest, the winding passes 70 C after:
- typical servo: not within 60 min, it settles below that;
- the hottest servo of a typical robot: 4 to 5 min (it settles at 75-79 C);
- the worst servo of 800, a weak copy: 0.4 min. It would settle at 135-150 C, past the 130 C we assume its insulation stands.

For the guide: walk about 4 minutes, then let it rest, and swap any servo that gets clearly hotter than the others.
These times rest on guessed heat numbers for the servo (research/servo.md calls them weak), in a 25 C room, from cold. Winding, not housing.
Nine variations of the gait (step rate, lift, stance, crouch) moved neither heat nor drift beyond noise, except 15% slower steps: 68 C settled in place of 75, but only 88% arrive.
So the queued training was withdrawn. Drift mostly comes from the gyro's assumed error (up to 0.02 rad/s), which no gait can see.

## Weak or not done
- **The model-error margin is NOT measured.** `python -m forge.margin tuck --slice 9` is written and resumable, its picture tested only with invented numbers; it never got its turn. The weight table above is the only part known: 90% holds at 2x, not at 3x (16 robots, so rough).
- **PPO was not tried on Tuck.** The plain gait passes 100 of 100, so there was little to win.
- A steadier variant exists (rock 1.9 deg, 87 mm/s, 100 of 100) but lifts the rear feet only 7 mm. Not shipped: C5, C6 and C7 passed with this gait. Recipe: crouch offsets x0.3 / x0.4, front lift x0.75, no press, duty 0.56.
- The gait was judged in our own simulator with a servo model partly built from judgement.
- C5 and C6 need 4-7 min each on the crowded laptop with 3 workers, over the 2 min aimed for.

## Traps
- **A planted weak motor can be weaker than its own friction.** `ServoParams.motor()` then gives a negative constant and the heat sum overflowed (a RuntimeWarning). It touched 0.5% of motors in the 25%-strength fault only; with real spreads 0 of 20,000. Fixed in `BankServo`.
- **A gait carries over.** Sesame's gait walked on Tuck untouched, 100 of 100. Start from a relative (`--keep`), not from nothing.
- **Feet that shuffle score well on a perfect floor.** Without a price on lift the search slides its feet. The score wants each foot 6-15 mm up; look at the strip picture (`checks/walk_strip.py`) every time.
- **Learn at 4 ms, judge at 2 ms.** Half the cost; distance differed by 3 mm in 54 (Sesame). Solver tolerance 1e-5 while learning: a third faster, same distance to 0.1 mm.
- **Load against the data sheet flatters weak motors.** A 50% copy at its limit reads 50%. `own_frac` divides by what that motor can do. C6 takes the worse of the two.
- **`policy.h` once came from unrounded numbers** and did not match `policy.json` in the eighth digit. It is now written from the file; `checks/walk_parity.py` guards it.
- **`checks/c1_sesame.py` writes `walk.npz` and `shove.npz` too** (the original firmware's gait). Run it with `--no-write`, or judge again with `--keep ... --minutes 0`.
- **MuJoCo takes the larger friction of two touching surfaces**, so a slippery floor must change both.
- Workers are started fresh ("spawn"), so a script that imports `forge.train` needs `if __name__ == "__main__":`.
- `servo.py` did not change on Linux, and neither did the fields of `policy.json` (its `model` is now a path relative to the file). `app/src/servo.js` needs nothing; `checks/app_servo_parity.mjs`: passes.
