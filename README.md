# robot-arm

ESP32-C3 SuperMini firmware for a 5-axis robot arm: a stepper-driven base with an AS5600 magnetic encoder, plus four hobby servos (shoulder, elbow, wrist, gripper). Built with PlatformIO and the Arduino framework.

## Pinout

| Signal | GPIO |
|---|---|
| Servo 0 – shoulder | 0 |
| Servo 1 – elbow | 1 |
| Servo 2 – wrist | 3 |
| Servo 3 – gripper / end effector | 4 |
| AS5600 SDA | 6 |
| AS5600 SCL | 7 |
| Stepper EN (active low) | 10 |
| Stepper STEP | 20 |
| Stepper DIR | 21 |

GPIO2, 8 and 9 are left unused on purpose (strapping pins; 8 is the LED, 9 the BOOT button). Serial runs over the USB-C port (USB CDC). All pins and limits live in [`include/config.h`](include/config.h).

Power the servos from their own 5–6 V supply and tie its ground to the board GND.

## Build and flash

```sh
pio run -t upload        # main firmware
pio device monitor       # serial console, 115200 baud
```

Bench tests:

```sh
pio run -e as5600_test  -t upload   # I2C scan + encoder readout
pio run -e servo_test   -t upload   # servo library sweep within config.h limits
pio run -e pwm_raw_test -t upload   # raw 50 Hz PWM sweep, no servo library
```

## Serial commands

`B<deg>` move base, `S<0-3> <deg>` move a servo, `A` read encoder, `P` toggle position printing. Example: `B90`, `S1 45`.
