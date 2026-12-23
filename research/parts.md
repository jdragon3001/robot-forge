# Parts: the electronics of a 9-servo robot (23 Dec 2026)

Records: `parts/*.yaml`. Prices are US dollars before tax and shipping. Each record says whether its page was opened (`fetched`) or only seen in a search result.

## Verdict

- One robot costs **$74.55** with 180 g of filament at $20/kg, so $5.45 is left under $80. (`forge/bom.py` adds 10% filament waste: $74.91.) Charger, wire, plugs, tax and shipping are not in it.
- Buying it from nothing costs **$126.64**, or **$139.54** with the $12.90 charger, because small parts come in packs.
- Power is split: an 8 A converter for the 8 leg servos and a small one for the brain, screen, IMU and neck servo. Both pass the 25% rule, both narrowly.
- **The pack must not go below 7.0 V under load.** The 8 A converter is specified from 7 V in, not 6 V.

## The stack

| Part | Qty | This robot, $ | Checkout, $ |
| --- | --- | --- | --- |
| MG90S servo, Waveshare | 9 | 23.31 | 23.31 |
| Waveshare ESP32-S3-Zero | 1 | 5.49 | 5.49 |
| ZTW UBEC 8A G2 (`bec_8a`) | 1 | 18.79 | 18.79 |
| SparkFun BabyBuck 5 V (`buck_mini`) | 1 | 5.95 | 5.95 |
| TATTU 2S 450 mAh, XT30 | 1 | 7.22 | 7.22 |
| 0.96 in OLED (5-pack) | 1 | 3.00 | 14.99 |
| MPU-6050 board (3-pack) | 1 | 2.70 | 8.09 |
| KCD1 switch (10-pack) | 1 | 1.09 | 10.89 |
| 1000 uF 16 V capacitor | 2 | 2.08 | 2.08 |
| M2 self-tapping kit: 18 of M2x8, 9 of M2x6 | 27 | 0.38 | 8.25 |
| M3 kit: 12 of M3x10, 12 nuts | 24 | 0.74 | 12.99 |
| Rubber feet (100-pack) | 4 | 0.20 | 4.99 |
| Filament, 180 g | | 3.60 | 3.60 |
| **Total** | | **74.55** | **126.64** |

Screw counts are a typical guess; the machine's own shopping list has the real ones. A whole 1 kg spool at checkout would add $16.40.

Waveshare ships from abroad and its shipping cost was not visible. With the servos and ESP32 from Amazon instead ($28.99 for ten, $11.51), one robot costs $83.36: over $80.

**No PCA9685.** The ESP32-S3 has 12 MCPWM outputs (Espressif FAQ, read 23 Dec) and 13 GPIO on its edges, enough for 9 servos and I2C. It has only 8 LEDC channels, so the usual Arduino servo code stops at 8.

## Current, all servos stalled

At 5 V: servo 0.77 A stalled (data sheet 0.75 A at 4.8 V and 0.86 A at 6 V; a shop measured 0.70 A at 5 V). ESP32 0.35 A and OLED 0.02 A are allowances. IMU 0.004 A.

| Load | Worst, A | With 25%, A | Supply, A | |
| --- | --- | --- | --- | --- |
| `bec_8a`: 8 leg servos | 6.16 | 7.70 | 8 continuous | passes, 0.3 A spare |
| `buck_mini`: neck servo and boards | 1.14 | 1.43 | 1.5 without a heatsink | passes, 0.07 A spare |
| Battery at 7.0 V, converters 88% efficient | 5.93 | 7.41 | 11 (derated) | passes |

- **The 8 A is a continuous rating by two shops' words** ("8A continuous, 15A peak"). Neither says what cooling that needs, and the maker's own data sheet was not found. Test it warm.
- SparkFun calls the BabyBuck a 3 A board with cooling, but tells users to stay under 1.5 A with no heatsink. A stick-on heatsink raises that to about 2.5 A.
- **Low battery:** no dropout figure is published for either converter. The BabyBuck is specified for 5 V out from 6.0 V in, and cuts in and out below that. The ZTW is specified from 7.0 V. Stop the legs at 7.0 V measured under load.
- If all eight leg servos were 10% worse than the data sheet, they would need 8.47 A with margin and 6.78 A without.
- At 6 V each servo stalls at 0.86 A and the legs would need 8.6 A: stay at 5 V.
- The battery's 75C label would mean 34 A. We count 11 A. Battery and stall figures need a bench test.
- Walking all the time at 0.25 A a servo gives about 11 minutes from 450 mAh (80% used), less with the 7.0 V stop.

## Sesame

- **Its own pack cannot meet the all-stalled rule.** Bambu's 14500 pack is limited to 3 A continuous. Eight stalled servos and the board draw about 5.6 A from it, 7.0 A with margin. Its protection trips only near 20 A.
- The XH plug pair we found has 26 AWG wire, good for about 2 A: use 22 AWG pigtails.
- Records now exist for every extra it lists, its S2 Mini and its battery. Still without a record: the 5 x 7 cm perfboard and its pin headers.

## Links

- 65 links tried on 23 Dec: 54 opened, 11 blocked by the shop, 0 dead.
- Of the 12 seen only in search results, 6 now point to pages we opened (servo, charger, both NEMA 17 motors, 28BYJ-48 and its board).
- Four opened but showed our reader no price: 608 bearing, shutter, rubber feet, 50 mm ball.
- Two are blocked: the capacitor and the omni wheel. So are two new ones, M2.5x5 screws and cable ties. Open these by hand before buying.

## Conflicts CAD must allow for

| Part | Sources disagree on | Do this |
| --- | --- | --- |
| MG90S | Ear height above the case bottom: 18.0-18.5 or 15.9-16.3 mm, two variants | Pocket open below |
| MG90S | Ear holes 27.75-28.32 mm apart; one calipered case 23.9 mm long, not 22.8 | Slots; print a gauge |
| Horns | Hub 6.7-7.4, arm 1.5-2.0, tip radius 15.6-16.75 mm | Gauge print or a clamped recess |
| OLED | Board 26 to 30 mm; no source for this board's holes | Clip frame, no posts |
| Battery | Maker's tolerance is +-5 x 2 x 2 mm; mass 28 to 37 g | Bay of 66x18x17 mm and a strap |
| MPU-6050 | 20.5-21 x 15.5-16 mm; holes unsourced | Tray and foam tape |
| KCD1 switch | Cutout 19.2x13.2 or 21.2x15 mm | Gauge first |
| 28BYJ-48 | Holes 35 or 32 mm apart; shaft offset unsourced | Slots |

## Not settled

- **200 mm ball:** no shop page for a true one could be opened. Details in `parts/ball_200.yaml`.
- **MG90S centre screw:** M2.5 is cited most, M2 also. Use the one in the bag.
- **Single horn arm length** (17 mm) and every size listed under `assumed` have no source.
- **Hole in plastic for the M3 insert:** the shop table says 4.0 mm, `forge/rules.py` uses 4.2 mm in CAD. A test hole decides.
- **Charger:** 0.85 A into 450 mAh is 1.9C, faster than the usual 1C.
