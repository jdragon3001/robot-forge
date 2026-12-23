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

**Behaviour.** Pins are low from the first line of setup. Servos switch on one every 160 ms. Speed commands expire (0.5 s from the phone). Tilt over 55 degrees for 0.2 s, or a drop, switches all servos off; they return after 2 s level and still. Battery under 7.0 V (1 s filter, then 3 s without recovery, so a dip from one step does not count): sleepy face, sit at 0.8 rad/s, then every servo off, and no walking until it reads 7.5 V. The control task is watched: 1 s stuck means a reset. Trims are kept in flash. The Wi-Fi password is made on the robot at first start, kept in its flash and shown on its screen, so no file or build contains it.

## First power-on, in this order
Do steps 1 to 5 with no horn on any servo. The legs cannot swing if they are not attached.
1. **USB only, battery out.** Upload with `python -m forge.firmware <m> --upload <port>` (`arduino-cli board list` names the port). If the port does not appear, hold BOOT, press RESET, let BOOT go. The first upload is always by USB.
2. **Read the board.** Open a terminal on the USB port (any baud rate) and type `status`. Level on the table it must say `grav=` near `0,0,-1`. Nose down: the first number rises above 0. Left side down: the second number rises. Turn it to the left by hand: the third `gyro` number is positive. If one of these is the other way round, `imu_axes` in the design is wrong: correct it there and build again, never swap wires to fix a sign.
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

## What the check proves
`checks/c7_firmware.py [machine]` compiles the sketch and starts that same flash image in Espressif's QEMU 9.2.2. Nothing is built specially for the emulator.

| Measured 2026-12-23 | Chip binary in QEMU | Same source, built for this computer |
| --- | --- | --- |
| Tuck, its own trained walk | 0.023 deg worst joint error over 630 ticks (12.6 s) of stand, walk, turn, push; walks 0.53 m and turns 85 deg as the simulation's own controller does; 1072 of 1280 KB flash, 51 KB RAM | not run |
| Bench walker (turned IMU, uneven centres) | 0.023 deg | 0.023 deg |
| Lamp with a light ring | 0.020 deg over all poses and pad positions | 0.020 deg |
| Mochi | MOCHI_PENDING | 0.020 deg |
| Sesame | SESAME_PENDING | 0.023 deg |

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
