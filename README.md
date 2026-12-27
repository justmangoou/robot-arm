# robot-arm

ESP32-C3 SuperMini firmware for a 5-axis robot arm: an open-loop stepper base, three hobby servos (shoulder, elbow, wrist), a fourth servo (MG90S 180°) that turns the gripper, one pump and one 3/2 solenoid valve. Built with PlatformIO and the Arduino framework. The PC app is in [`tools/`](tools/) (`tools/arm_app.py`).

## Pinout

| Signal | GPIO |
|---|---|
| Servo 0 – shoulder (20kg) | 0 |
| Servo 1 – elbow (MG996R) | 1 |
| Servo 2 – wrist (MG90S) | 3 |
| Servo 3 – gripper turn (MG90S 180°) | 10 |
| Pump + 3/2 valve (one HW-517 PWM input) | 5 |
| Stepper STEP | 20 |
| Stepper DIR | 21 |
| Master arm I2C SDA / SCL (2 x ADS1115, 0x48 and 0x49) | 6 / 7 |

The TMC2208 EN pin is soldered to GND (driver always on). GPIO2, 8 and 9 are left unused on purpose (strapping pins; 8 is the LED, 9 the BOOT button); GPIO4 gave no output on this board; GPIO6 and 7 are the I2C bus of the master arm. Serial runs over the USB-C port (USB CDC). All pins, limits and tuning values live in [`include/config.h`](include/config.h), which also lists what can be changed from the console without re-uploading. Wiring diagram: [`schematics/wiring.png`](schematics/wiring.png) (still shows the AS5600, which is no longer used).

## Power

12 V 15 A supply feeds the TMC2208 and an XL4016 buck set to 5.5 V (servos). A second buck (LM2596) on the same 12 V supply feeds only the pump and valve, so the pump cannot pull down the servo supply; never join the two buck outputs. The pump is a 5.5-6 V part: power its MOSFET module from the LM2596 (5 to 6.2 V, measured before connecting the pump), never from 12 V. All grounds are common. Tie TMC2208 MS1 and MS2 to GND (1/8 microstepping, `kMicrosteps` in `config.h`). The ESP32 is powered only by the USB cable to the PC: leave its 5V pin unconnected, but join its GND to the supply ground.

## Layout

Headers are in `include/`, implementations in `src/`.

| Files | Job |
|---|---|
| `include/config.h` | pins, joint limits, speeds |
| `src/main.cpp` | startup and main loop |
| `console.h` / `.cpp` | serial commands |
| `base_axis.h` / `.cpp` | base stepper (open loop, remembers its angle) |
| `servo_joints.h` / `.cpp` | servo joints (S0..S3) |
| `suction.h` / `.cpp` | pump and valve |
| `master_pots.h` / `.cpp` | master arm: reads 5 pots + suction switch, sends raw counts |
| `lib/arm-math/` (`include/`, `src/`) | calculations: angles, steps, servo pulses |

## Build and flash

```sh
pio run -t upload        # firmware
pio device monitor       # serial console, 115200 baud
```

## Base

The base runs open loop: its angle comes from the step count. The angle is saved in flash once the base has stood still for a second, so after a reset or power-off it carries on from where it stopped. If it was turned by hand while off, turn it to the zero mark and type `Z`.

If the base turns more or less than commanded, measure it and type `BFIX <commanded> <real>` (or set `BSCALE <k>` directly).

## Serial commands

Open `pio device monitor`, type a command and press Enter. `?` lists them all with the current limits.

| Command | Action |
|---|---|
| `B <deg>` | base, -175 to 175 |
| `S0` / `S1` / `S2` / `S3 <deg>` | shoulder / elbow / wrist / gripper turn |
| `U1` / `U0` | suction on / off (pick up / release) |
| `H` / `REACH` | home / reach pose |
| `X` | stop motion (suction stays as it is) |
| `OFF [n]` | servo n (or all) limp |
| `P` | positions |
| `Z` | this base position is 0 |
| `BSPEED [v]`, `BFIX c r`, `BSCALE [k]` | base speed / step scale |
| `LIM n a b`, `SETHOME`, `SETREACH`, `DB` | servo setup (saved) |
| `MIMIC 1` / `MIMIC 0` | master arm: send `A j1 j2 j3 j4 j5 sw vref` (raw ADC counts, -1 = failed) every 20 ms / stop. `A ERR 0x48` = that module does not answer |
| `I2C` | list the I2C addresses that answer on GPIO6/7 (should be `I2C 0x48 0x49`) |
| `?` | help |

Servos get no signal at power-up, so nothing moves until you command it. On its first command a joint starts from its last saved position (home if none), then ramps to the target. Servos are woken one at a time (`kServoWakeGapMs`). That first step is at full servo speed: if the joint was moved or sagged while off, it snaps back, so support the arm. Servo positions are commanded values, not measured.
