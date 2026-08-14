# Reaction Wheel Pendulum

A reaction wheel pendulum that swings itself up from the hanging position and balances near vertical using torque from a spinning flywheel.

Built by [Hrutvik Owal](https://www.linkedin.com/in/hrutvikowal/).

## What is in this repo

This is a selected public release of the project, not a dump of every local experiment.

```text
firmware/rwp_lqr_v16/        ESP32 firmware with swing-up + LQR balance
firmware/rwp_rl_interface/   experimental RL / system-identification interface
rl/python/                   Bluetooth tooling for RL/sysID experiments
tools/rwp_tuner.py           Bluetooth runtime tuning helper
control/                     LQR gain calculation/reference script
hardware/cad/3d-model/       STEP model
hardware/pcb/                Gerber zip
docs/                        bring-up notes and hardware lessons
```

## Hardware

- ESP32 DevKitC V4
- SimpleFOC Mini motor driver
- 2208 80KV gimbal motor
- MT6816 magnetic encoder over SPI
- MPU6050 IMU over I2C
- 3S / 12 V battery pack
- Battery monitoring through a resistor divider into ESP32 GPIO 34
- Custom PCB used mainly for module mounting and wire management

## Quick start

Use this path if you want to flash the firmware that actually balanced this prototype.

1. Install the ESP32 Arduino core.
2. Install the Arduino libraries `SimpleFOC` and `SimpleFOCDrivers`.
3. Open `firmware/rwp_lqr_v16/rwp_lqr_v16.ino`.
4. Copy `firmware/rwp_lqr_v16/arduino_secrets.example.h` to `arduino_secrets.h`.
5. Put your own WiFi credentials in `arduino_secrets.h`.
6. Select an ESP32 DevKitC / ESP32 Dev Module style board.
7. Flash the sketch.
8. Pair with the Bluetooth device named `RWP`.
9. Let the pendulum hang still.
10. Send `START` over Bluetooth.

`START` captures the hanging zero, swings the pendulum up, brakes near vertical, and hands off into LQR balance.

## Main firmware

The main sketch is:

```text
firmware/rwp_lqr_v16/rwp_lqr_v16.ino
```

It runs:

1. hanging-zero capture,
2. one-shot swing-up,
3. brake/catch near vertical,
4. LQR balance control.

The Bluetooth command to start the full sequence is:

```text
START
```

`ARM` is still available for direct LQR-only balancing when the pendulum is already near upright. `OFF` disarms.

## Which firmware should I use?

- Use `firmware/rwp_lqr_v16/` for the working swing-up + balance demo.
- Use `firmware/rwp_rl_interface/` only if you are doing RL, telemetry, or system-identification experiments from Python.

The RL firmware is intentionally more of a sensor/actuator interface. It is not the easiest starting point if you just want the pendulum to swing up and balance.

## Wiring used on this build

These pins are baked into the current firmware.

| Function | ESP32 pin |
| --- | --- |
| SimpleFOC IN1 | GPIO 25 |
| SimpleFOC IN2 | GPIO 26 |
| SimpleFOC IN3 | GPIO 32 |
| SimpleFOC enable | GPIO 33 |
| MT6816 SCK | GPIO 18 |
| MT6816 MISO | GPIO 19 |
| MT6816 MOSI | GPIO 23 |
| MT6816 CS | GPIO 5 |
| MPU6050 SDA | GPIO 21 |
| MPU6050 SCL | GPIO 22 |
| Battery sense | GPIO 34 |

The PCB in `hardware/pcb/` was mainly used to keep the modules and wiring tidy. Check the Gerber and the firmware pin block together before copying the design.

## Current tuned values

The LQR gains currently baked into the firmware are:

```text
K_psi    = -93.5109
K_psidot = -12.9825
K_wheel  = -0.238808
```

The swing-up/catch constants were tuned experimentally on the physical build. They are in the firmware as runtime-tunable defaults and can be adjusted over Bluetooth.

The script in `control/lqr_gain_calculation.py` is a model/reference calculator, not a perfect reproduction of the final bench-tuned values. It documents the simple linear model and prints both:

- a model-derived starting point, and
- the firmware values that actually balanced this hardware.

Expect to retune if your mass distribution, pivot friction, battery voltage, motor, encoder orientation, or IMU mounting differs.

## Before flashing

Both firmware folders include:

```text
arduino_secrets.example.h
```

Copy it to:

```text
arduino_secrets.h
```

Then put your own WiFi credentials in that local file. The real secrets file is ignored by git.

Required Arduino libraries:

- SimpleFOC
- SimpleFOCDrivers
- ESP32 Arduino core

## Important build notes

Read these before making a PCB or trusting the controller:

- [MT6816 HVPP note](docs/mt6816-hvpp-note.md)
- [Bring-up notes](docs/bringup-notes.md)
- [Firmware triage notes](docs/firmware-triage.md)

The big lessons were:

- the MT6816 `HVPP` pin can silently put the encoder in the wrong mode for SPI,
- the IMU gyro sign/orientation must match the angle convention,
- the battery divider math needs to agree with a multimeter,
- the motor voltage limit should track measured battery voltage.

## Bring-up checklist

Before trying a full swing-up, check these in order:

1. Encoder reads smoothly over a full wheel rotation.
2. MT6816 is in the correct mode for SPI. Do not casually tie `HVPP` low.
3. Motor phase order / sensor direction produce stable SimpleFOC motion.
4. Battery voltage shown by firmware agrees with a multimeter.
5. With the pendulum hanging still, send `ZERO`.
6. Tip the arm by hand and check that `psi` and `psi_dot` signs agree.
7. Only then try `START`.

If the pendulum drives itself away from upright, stop and check sign conventions before changing gains.

## Status

This prototype has balanced from a self swing-up, but it is still experimental and not fully reliable. Treat the code as a working reference for this exact hardware, not a drop-in controller for every reaction wheel pendulum.
