# Firmware triage (2026-08-11)

There are two distinct problems mixed together in the sketch history.

## Battery voltage

The physical board described in the field log is the ID04 divider: 10 kOhm from
the pack to `VBAT_SENSE`, 1 kOhm from `VBAT_SENSE` to ground, and `VBAT_SENSE`
on ESP32 GPIO34. Therefore:

```
Vpack = Vsense * (10k + 1k) / 1k = Vsense * 11
```

The old LQR and RL code instead multiplied an uncalibrated 12-bit ADC count by
`0.01023`. That number was fitted during a USB-tethered test and is not a
portable ADC conversion. It explains why the displayed value can disagree
with a meter even when the divider is wired correctly.

`arduino/rwp_lqr_v16` and `rl/arduino/rwp_rl_interface` now use the ESP32
calibrated `analogReadMilliVolts()` API, select 11 dB attenuation, average eight
samples, and apply the physical factor 11. The LQR sketch also seeds its filter
from the first real sample instead of slowly converging from a hard-coded 12 V.

The first hardware validation should be battery-only (USB unplugged): print the
raw/calibrated sense reading and measure the pack directly at the same instant.
If the error is a constant scale factor, measure the two actual divider
resistors and replace 11 with `(Rtop + Rbottom) / Rbottom`. If it changes with
USB attached, the two setups are measuring different rails or have a ground
problem; do not “fix” that with another empirical slope.

## IMU convention

The current RL and LQR pipelines agree on the convention supported by the
2026-08-10/11 bench notes:

* MPU6050 configured for +/-4 g and +/-1000 dps.
* The pendulum angle is in the X-Y plane: `angle_accel = atan2(ay, ax)`.
* Rotation rate is the Z gyro (`gz`), converted from counts with 32.8 LSB/(deg/s).
* The hand-rotation test found raw `gz` opposite the increasing `atan2(ay,ax)`
  direction, so the runtime rate is negated and then bias-corrected.
* Accelerometer correction is rejected when total acceleration differs from 1 g
  by more than 15%; otherwise the filter is gyro-only during motor/swing
  acceleration.

The older RL expression `atan2(ax, az)` was explicitly wrong for this mount and
has been removed from the active interface path. `Wire.begin(21, 22)` is now
explicit in RL as it already was in LQR. Do not copy the older v4/v5/v13
`atan2(ay,ax)` code without also checking its gyro range/sign and seam handling;
those sketches use different filter and calibration implementations.

## Which sketches matter

* `arduino/rwp_lqr_v16`: direct-voltage LQR commissioning firmware.
* `rl/arduino/rwp_rl_interface`: RL telemetry/action interface; its `theta`,
  `theta_dot`, `vbat`, and `v_applied` fields are the data contract consumed by
  `rl/python`.
* `arduino/rwp_v9_kickstart`, `rwp_spintest`, and the numbered `RWP_main_*`
  sketches are historical experiments, not additional sources of truth.

Motor FOC calibration and mechanical torque loss are separate issues. A correct
IMU and battery reading cannot compensate for a slipping encoder magnet or a
stale `zero_electric_angle`; those remain explicit pre-balance bench checks.
