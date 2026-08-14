# Reaction Wheel Pendulum

A reaction wheel pendulum that swings itself up from the hanging position and balances near vertical using torque from a spinning flywheel.

Built by [Hrutvik Owal](https://in.linkedin.com/in/hrutvik-owal-5b84b8185).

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

## Current tuned values

The LQR gains currently baked into the firmware are:

```text
K_psi    = -93.5109
K_psidot = -12.9825
K_wheel  = -0.238808
```

The swing-up/catch constants were tuned experimentally on the physical build. They are in the firmware as runtime-tunable defaults and can be adjusted over Bluetooth.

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

## Status

This prototype has balanced from a self swing-up, but it is still experimental and not fully reliable. Treat the code as a working reference for this exact hardware, not a drop-in controller for every reaction wheel pendulum.
