# Bring-up notes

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
