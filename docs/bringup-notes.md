# Bring-up notes

Start with `firmware/rwp_lqr_v16/` if the goal is the demo behavior: hanging start, swing-up, catch, and LQR balance. Use the RL firmware only when you want Python to own the control loop.

## Minimal sequence

1. Flash `firmware/rwp_lqr_v16/rwp_lqr_v16.ino`.
2. Pair to the Bluetooth device named `RWP`.
3. Let the pendulum hang still.
4. Send `START`.
5. Keep a hand near power / reset during early tests.

`START` performs the hang-zero capture automatically, then runs the tuned swing-up and catch sequence.

## Wiring table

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

## IMU convention

The working LQR firmware and RL interface now use the same physical convention:

- `psi = 0` near upright
- hanging down is near `+/-pi`
- accelerometer angle is derived from `atan2(ay, ax)`
- gyro uses the Z axis
- on this build the gyro sign is negated with `GYRO_SIGN = -1`

Bench check: tip the pendulum by hand toward the direction defined as positive `psi`. `psi` and `psi_dot` should have the same sign while it is moving that way. If they disagree, the derivative term fights the controller.

## Battery voltage

The ESP32 ADC reads the divided battery voltage on GPIO 34. The ID04 PCB uses a 10 kOhm / 1 kOhm divider, so the firmware multiplies the calibrated ADC millivolts by 11.

The motor voltage ceiling tracks the measured pack voltage, then clips to the absolute configured safety limit. This keeps the swing-up and LQR behavior from drifting as the 3S battery sags.

## Current tuned controller

The final hand-tuned LQR vector in the firmware is:

```text
K = [-93.5109, -12.9825, -0.238808]
```

The firmware command is:

```text
u = -(K_psi * psi + K_psidot * psi_dot + K_wheel * wheel_speed)
```

The current swing-up profile is experimental and hardware-specific. It worked on this prototype, but it is not a polished universal controller.
