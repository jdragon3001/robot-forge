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

**First power-on.** Type `status` on USB at any baud rate. On the phone page: "Trim the joints", Centre, then fit the horns.

