# robot-arm

ESP32-C3 SuperMini firmware for a 5-axis robot arm: a stepper-driven base with an AS5600 magnetic encoder, four hobby servos (shoulder, elbow, wrist, gripper) one pump and one 3/2 solenoid valve. Built with PlatformIO and the Arduino framework.

## Pinout

| Signal | GPIO |
|---|---|
| Servo 0 – shoulder (20kg) | 10 |
| Servo 1 – elbow (MG996R) | 0 |
| Servo 2 – wrist (MG90S) | 1 |
| Servo 3 – gripper (MG90S) | 3 |
| Pump + 3/2 valve (one HW-517 PWM input) | 5 |
| AS5600 SDA | 6 |
| AS5600 SCL | 7 |
| Stepper STEP | 20 |
| Stepper DIR | 21 |

The TMC2208 EN pin is soldered to GND (driver always on). GPIO2, 8 and 9 are left unused on purpose (strapping pins; 8 is the LED, 9 the BOOT button). Serial runs over the USB-C port (USB CDC). All pins, limits and tuning values live in [`include/config.h`](include/config.h). Wiring diagram: [`schematics/wiring.png`](schematics/wiring.png).

## Power

12 V 15 A supply feeds the TMC2208 and an XL4016 buck set to 5.5 V (servos, pump and valve). The pump is a 5.5-6 V part: power its MOSFET module from the 5.5 V rail, never from 12 V. All grounds are common. Tie TMC2208 MS1 and MS2 to GND (1/8 microstepping, `kMicrosteps` in `config.h`). The ESP32 is powered only by the USB cable to the PC: leave its 5V pin unconnected, but join its GND to the supply ground.

## Layout

Headers are in `include/`, implementations in `src/`.

| Files | Job |
|---|---|
| `include/config.h` | pins, joint limits, speeds, closed-loop settings |
| `src/main.cpp` | startup and main loop |
| `console.h` / `.cpp` | serial commands |
| `base_axis.h` / `.cpp` | stepper motion, closed loop, calibration, faults |
| `base_encoder.h` / `.cpp` | AS5600 reading, magnet check, saved calibration |
| `servo_joints.h` / `.cpp` | four servo joints |
| `suction.h` / `.cpp` | pump and valve |
| `lib/arm-math/` (`include/`, `src/`) | calculations: angles, encoder counts, steps, servo pulses |
| `examples/` | bench tests |

## Build and flash

```sh
pio run -t upload        # robot_arm firmware (default)
pio device monitor       # serial console, 115200 baud
```

Bench tests:

```sh
pio run -e as5600_test -t upload   # I2C scan + encoder readout
pio run -e servo_test  -t upload   # non-stop sweep of J2 (shoulder) only
```

## Base setup (once)

The AS5600 must sit over a diametric magnet on the base **output** shaft.

1. `E` should report `magnet=ok`.
2. Turn the base by hand (12 V off) to the middle of its travel.
3. With 12 V on and room to turn 15 degrees, type `CAL`. It learns the encoder direction, checks the step scaling, saves both and takes this position as 0.
4. To choose a different 0 later, move there and type `Z`.

Without calibration the base runs open loop and 0 is wherever it was at power-up. Once calibrated it moves to absolute angles, corrects the final position, and stops with a fault if the motor does not follow or the encoder drops out (`CLEAR` to resume).

## Serial commands

Open `pio device monitor`, type a command and press Enter.

| Command | Action |
|---|---|
| `B <deg>` | base, -170 to 170 |
| `S0 <deg>` | shoulder, 33.1 to 116.4 |
| `S1 <deg>` | elbow, 7 to 170 |
| `S2 <deg>` | wrist, 0 to 90 |
| `S3 <deg>` | gripper, 0 to 180 |
| `U1` / `U0` | suction on / off (pick up / release) |
| `H` | home |
| `X` | stop motion (suction stays as it is) |
| `P` | positions |
| `E` | encoder and magnet status |
| `CAL` / `Z` | calibrate base / set zero |
| `CLEAR` / `FORGET` | clear a fault / erase calibration |
| `?` | help |

Servos get no signal at power-up, so nothing moves until you command it. On its first command a joint starts from its last saved position (home if none), then ramps slowly to the target. Servos are woken one at a time (`kServoWakeGapMs`). That first step is at full servo speed: if the joint was moved or sagged while off, it snaps back, so support the arm. Speeds are in `config.h`. Servo positions are commanded values, not measured.
