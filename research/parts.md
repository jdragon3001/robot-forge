# Parts: the electronics of a 9-servo robot (23 Dec 2026)

Records: `parts/*.yaml`. Prices are US dollars before tax and shipping. Each record says whether its page was opened (`fetched`) or only seen in a search result.

## Verdict

- One robot uses **$76.98** of parts, under $80, with $3.02 to spare. That leaves out the charger, wire, plugs and filament.
- Buying it from nothing costs **$131.96**, or **$141.54** with the $9.58 charger, because small parts come in packs.
- It needs **two** 5 A converters. One 5 A or one 8 A converter does not reach the 25% margin.

## The stack

| Part | Qty | This robot, $ | Checkout, $ |
| --- | --- | --- | --- |
| MG90S servo (10-pack) | 9 | 26.10 | 28.99 |
| Waveshare ESP32-S3-Zero | 1 | 5.49 | 5.49 |
| Hobbywing UBEC 5A V2-Air | 2 | 27.98 | 27.98 |
| TATTU 2S 450 mAh, XT30 | 1 | 7.22 | 7.22 |
| 0.96 in OLED (5-pack) | 1 | 3.00 | 14.99 |
| MPU-6050 board (3-pack) | 1 | 2.70 | 8.09 |
| KCD1 switch (10-pack) | 1 | 1.09 | 10.89 |
| 1000 uF 16 V capacitor | 2 | 2.08 | 2.08 |
| M2 self-tapping kit: 18 of M2x8, 9 of M2x6 | 27 | 0.38 | 8.25 |
| M3 kit: 12 of M3x10, 12 nuts | 24 | 0.74 | 12.99 |
| Rubber feet (100-pack) | 4 | 0.20 | 4.99 |
| **Total** | | **76.98** | **131.96** |

Screw counts are a typical guess; the machine's own shopping list has the real ones. The ESP32 is $11.51 on Amazon if you do not want to wait for Waveshare's shipping: the share becomes $83.00, over the limit. Leaving out the IMU, which walking by a fixed gait does not need, makes that $80.30, still 30 cents over.

**No PCA9685.** The ESP32-S3 has 12 MCPWM outputs (Espressif FAQ, read 23 Dec) and 13 GPIO on its edges, enough for 9 servos and I2C. It has only 8 LEDC channels, so the usual Arduino servo code stops at 8.

## Current, all servos stalled

At 5 V: servo 0.77 A stalled (data sheet 0.75 A at 4.8 V and 0.86 A at 6 V; a shop measured 0.70 A at 5 V). ESP32 0.35 A and OLED 0.02 A are allowances. IMU 0.004 A.

| Load | Worst, A | With 25%, A | Supply, A | |
| --- | --- | --- | --- | --- |
| Whole robot | 9 x 0.77 + 0.374 = 7.30 | 9.13 | 2 x 5 = 10 | passes |
| Converter A: 5 servos | 3.85 | 4.81 | 5 | passes |
| Converter B: 4 servos and boards | 3.45 | 4.32 | 5 | passes |
| Battery at 6.6 V, converter 88% efficient | 6.29 | 7.86 | 11 (derated) | passes |

- The margin on converter A is thin. If all five servos were 10% worse than the data sheet, they would need 5.16 A with margin, so it would miss by 0.16 A. The converter also carries 15 A peaks.
- One ZTW 8A converter ($18.79) saves $9.19 and 28 g. It covers a full stall 1.10 times, not 1.25.
- At 6 V each servo stalls at 0.86 A and converter A would need 5.38 A: stay at 5 V.
- The battery's 75C label would mean 34 A. We count 11 A. Battery and stall figures need a bench test.
- Walking all the time at 0.25 A a servo gives about 11 minutes from 450 mAh (80% used).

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
- **Charger:** about 0.8 A into 450 mAh is 1.8C, faster than the usual 1C.
