# Firmware: how it works, what is proven, what is not

One firmware for every machine. `uv run python -m forge.firmware <machine>` writes `machines/<m>/build/firmware/<m>/`, compiles it and records flash and RAM in `size.json`.

| File (firmware/robot/) | Job |
| --- | --- |
| brain.h | All motion maths: state machine, tilt filter, walk, limits, joint angle to pulse. No Arduino calls |
| shell.h | Text commands, the same on USB, UART and in the Mac build |
| servo_out.h | Pulses by MCPWM (S3, 12 outputs) or LEDC (S2, C3) |
| imu.h, face.h, web.h, robot.ino | MPU-6050, eyes on the OLED, phone page, tasks, flash, watchdog |
| config.h, policy.h (generated) | Pins, signs, centres, limits, poses from the CAD; the trained walk |

**Pins.** `firmware/pins.json` holds the choice for the ESP32-S3-Zero; the generator refuses double pins, strapping, flash and USB pins, and a battery pin that is not on ADC1.

**Battery sense (parts list).** 100k from battery + (after the switch) to GPIO1, 47k from GPIO1 to ground, 100 nF beside the 47k; 1% resistors. 8.4 V reads 2.69 V. The pair and the ADC together can be wrong by about 0.25 V at 7 V [calculated], so if the converter truly quits at 7.0 V, set `supply.v_batt_low` to 7.2.

**Behaviour.** Pins are low from the first line of setup. Servos switch on one every 160 ms. Speed commands expire (0.5 s from the phone). Tilt over 55 degrees for 0.2 s, or a drop, switches all servos off; they return after 2 s level and still. Battery under 7.0 V (1 s filter, then 3 s without recovery, so a dip from one step does not count): sit at 0.8 rad/s, every servo off, "BATTERY EMPTY, switch off, then unplug" on screen and page, and no walking until it reads 7.5 V. 30 s after the flat reading the screen and Wi-Fi go off and the chip goes into deep sleep; only RESET wakes it. **The switch and the plug are still the real end**: converter and servos keep drawing their own idle current, which software cannot stop [not measured].

**No battery reading.** On a robot with a battery pin, half a second under 2.5 V (wire off, 100k open, or USB only) or above 8.8 V (47k open) sits it down, frees the servos and shows "NO BATTERY READING". It neither walks nor stands until the reading is back and Wake is pressed. After 10 minutes like that, with no computer on the USB cable, it goes to sleep too. At power-on no servo gets power before the battery reads well. Sesame and the lamps have no battery pin, so none of this protects them.

**Watchdog, trims, Wi-Fi.** The control task is watched: 1 s stuck means a reset. Trims are kept in flash. The Wi-Fi password is made on the robot at first start, kept in its flash and shown on its screen, so no file or build contains it.

## First power-on, in this order
Do steps 1 to 5 with no horn on any servo. The legs cannot swing if they are not attached.
1. **USB only, battery out.** Upload with `python -m forge.firmware <m> --upload <port>` (`arduino-cli board list` names the port). If the port does not appear, hold BOOT, press RESET, let BOOT go. The first upload is always by USB.
2. **Read the board.** Open a terminal on the USB port (any baud rate) and type `status`. Level on the table it must say `grav=` near `0,0,-1`. Nose down: the first number rises above 0. Left side down: the second number rises. Turn it to the left by hand: the third `gyro` number is positive. On USB alone it also says `mode=nobatt`: no battery is read, that is right here. If one of these is the other way round, `imu_axes` in the design is wrong: correct it there and build again, never swap wires to fix a sign.
3. **Pull the USB cable out, then measure the converter, servos still unplugged.** Whether this board keeps USB power and its 5 V pin apart is not known here, so never have both on. Battery in, switch on: 5 V rail between 4.8 and 5.2 V. The status line on the phone page must show `vbat` within 0.3 V of a meter on the battery. From here on use the phone page.
4. **Plug in the servos.** At power-up they switch on one after another, 0.16 s apart, and hold still. A buzzing or hot servo: switch off, unplug it.
5. **Prove the pins.** Under "Trim the joints" press + at fl_knee five times: that servo must move and no other. Put it back with -. Do this for every joint. A wrong one is a plug in the wrong place.
6. **Fit the horns.** On the phone page, "Trim the joints", Centre (`pose zero`). Now every servo stands at the angle the CAD draws. Push each horn on so its leg matches the picture; the spline allows steps of about 17 degrees (21 teeth, from memory, not read from a data sheet), so expect up to 9 degrees left over.
7. **Trim.** Use + and - (1 degree each, 20 at most) until every joint matches the picture, then Save. More than 10 degrees means: take the horn off and move it one tooth.
8. **Hold it in the air** by its body and press forward for a second: legs step, nothing touches the shell. Then the floor, at half stick.
9. **Straight line.** Drive 1 m. If it curves the same way each time, one knee is off by a degree or two: trim that one. The gyro corrects small errors by itself.

**Stop.** "Motors off" on the page, or the switch. Laying it on its side also lets every servo go in 0.2 s.
**Wi-Fi.** The name and password are on the robot's screen for the first 20 s; `wifi` on USB prints them.

## Bodies that stay put (lamp family)
- **Alone**, it looks around: a random point within 80 % of its joints' range, the middle most often, or (one time in three) a small tilt; smooth start and stop, 0.7 rad/s at most, then 0.8 to 3.8 s still. The eyes set off before the head and blink as it starts. It begins 20 s after power-on, 6 s after the pad is let go, 8 s after a pose button. "Look around" on the page switches this off.
- **Centre and sleep** last until Wake or another button, so nothing turns while a horn goes on.
- **The pad** points the head: its edge is the end of the joint. Right is the robot's own right, as in the guide and on the pose buttons.
- **Light ring** (SK6812 RGBW, warm white channel only): 1.5 s fade, slider, on/off, remembered after a power cut. Full brightness is level 245 of 255, which by the part record (18 mA per LED, 12 mA for the ring's chips) stays at its 0.22 A.
- Machines without an IMU in their parts (lamps, Sesame) never pretend to have one: they cannot notice a fall, and Sesame walks by its clock alone.

## Orbit, the photo turntable
It is not a robot, so it has its own program: `firmware/rig/`, built with `python -m forge.firmware rig`; numbers from the CAD through `forge/rig_firmware.py`.
- **A scan**: 10 s to open the camera, arm to its lowest height, the plate takes up its gears' play (8 deg back and forth), then for every photo: turn, 1 s still, volume-up key over Bluetooth, 1.5 s for the phone to save. 24 (or 13) photos in a turn at 15, 40 and 65 deg: 72 photos in 4.2 min, or 39 in 2.6 min. Then coils off, and the servo lets go with the arm at its lowest.
- **Use**: join its Wi-Fi, open http://192.168.4.1; start, stop, progress. The board's BOOT button starts and stops too. It never starts by itself at power-on.
- **First the arm test**: the lift's direction (`LIFT_DIR`, longer pulse = arm down) is worked out from the gears, not tried. The page moves the arm 6 deg up from the middle, slowly, and asks whether it rose; "No, it sank" turns it round for good. Until that is answered it refuses to scan.
- **Stop** cuts the coils at once and holds the arm for 30 s, so the phone does not drop.
- **Phone lost**: the scan waits and makes the same photo when it is back.
- **No Bluetooth shutter**: "Start with timer" moves the plate just after each beat of the camera's own interval timer.
- **Motor**: one turn is 4075.77 half steps, not 4096. Read: [an owner opened one and counted the teeth](https://forum.arduino.cc/t/geared-stepper-motor/71308) (read 2026-12-23), others there measured 4076; one owner says 4096, so look at a pencil mark after the first scan. The fraction is carried from the start of the scan and never adds up. Coils fire in the order IN1, IN2, IN3, IN4.
- **Checked** by `checks/c7_rig.py`: a model of the rotor follows the coils. Each photo at the CAD's plate angle within 0.044 deg, back at the start 0.32 step short after 3 turns, 72 and 39 presses, stop in 25 tries at random moments, and three planted faults caught (64:1 motor, 2:1 lift gear, wrong lift direction). The compiled binary (1279 of 3072 KB flash, 50 KB RAM) gives the same numbers in the emulator; its writes to the output registers fire pins 1, 2, 4, 6 in the right order. Wi-Fi, Bluetooth and the servo pulse are not started there.
- **Not tried**: a real motor and servo, pairing, and whether a given camera app shoots on a Bluetooth volume key.

## What the check proves
`checks/c7_firmware.py [machine]` compiles the sketch and starts that same flash image in Espressif's QEMU 9.2.2. Nothing is built specially for the emulator.

| Measured 2026-12-23 | Chip binary in QEMU | Same source, built for this computer |
| --- | --- | --- |
| Tuck, its own trained walk | 0.023 deg worst joint error over 630 ticks (12.6 s) of stand, walk, turn, push; walks 0.53 m and turns 85 deg as the simulation's own controller does; broken battery wire (0.3 V and 9.6 V) and flat battery to deep sleep pass; 1083 of 1280 KB flash, 51 KB RAM | not run |
| Bench walker (turned IMU, uneven centres) | 0.023 deg; the rest of that run stopped at the test's own restart step, fixed since and not run again | 0.023 deg |
| Lamp with a light ring | 0.020 deg over all poses and pad positions; light and registers right. It sat too still by itself (18 %); changed since, seen fixed only in the native build | 0.020 deg |
| Mochi (lamp body, pan and tilt) | 0.020 deg; alone for 50 s it made 39 looks and moved 31 % of the time, at 0.71 rad/s at most; 1061 of 1280 KB flash, 50 KB RAM | 0.020 deg |
| Sesame (its program on an S3; its own S2 board has no emulator) | 0.023 deg over 630 ticks; walks 0.53 m, turns 79 deg; 1072 of 1280 KB flash. The S2 build itself: 1070 of 1280 KB, 79 KB RAM, compiled before the battery changes | 0.023 deg |

The joints' angles come from the reported pulses by the CAD's numbers, never by `config.h`, and move the MuJoCo robot, whose simulated IMU goes back to the chip. One servo turned round in `config.h` gives 65 to 130 deg of error and is caught every time. The rest is rounding: pulses have steps of 0.5 us, 0.045 deg.

| Exercised in the binary | Not exercised, needs the real board |
| --- | --- |
| ROM, bootloader, both cores, FreeRTOS, serial port | Wi-Fi, phone page over the air (the page itself was tried in a browser against the native build) |
| Tilt filter, walk policy, limits, state machine in the chip's own float maths | I2C: the MPU-6050 and OLED drivers. Readings come over serial instead, in the sensor's own axes |
| Trims saved to flash and read back after a restart | The control task's own 50 Hz clock: in the check each reading is one tick |
| MCPWM and GPIO matrix registers: right pin, right width (read from QEMU's log of register writes) | The pulse on the pin, its 20 ms period, the servo's real answer |
| | ADC battery reading, brown-outs, USB, the watchdog reset |

**Two traps of the emulator.** An empty eFuse makes ESP-IDF calibrate the ADC at boot and wait for ever, before `setup()`: `forge/hil.py` gives the emulated chip an eFuse with "ADC calibrated" set, as sold chips have. And the serial port loses lines over 128 bytes. The ESP32-S2 (Sesame's board) has no emulator: its firmware is compiled, and its maths runs only in the native build (`--native`).

**Build time.** All machines are compiled in one place, `firmware/.arduino/stage/<chip>`, so the libraries are built once per chip.
