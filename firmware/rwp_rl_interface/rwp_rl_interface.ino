/* =====================================================================
 * RWP RL INTERFACE FIRMWARE  --  v15-rl (WiFi OTA smoke test -- no functional change)
 * ESP32-WROOM-32E | SimpleFOC Mini (DRV8313) | 2208 80KV | MT6816 (VSPI)
 * MPU6050 (I2C) | Bluetooth Classic SPP | 3S
 *
 * Role: ESP32 is a dumb sensor/actuator interface, with no opinion about
 * control strategy. The Python RL agent owns the ENTIRE task -- hang to
 * upright, swing-up included -- in ST_RL. The board only samples sensors,
 * applies the commanded voltage, and enforces two hard safety limits
 * (wheel overspeed, link loss). The scripted kick/pump/catch swing-up that
 * used to live here was deleted 2026-08-11; see the note above setup().
 *
 * MODE_LOCKSTEP (default, use this for RL):
 *   Each control tick: sample -> send telemetry -> BLOCK until action
 *   arrives (or times out) -> apply action -> hold until next tick.
 *   Zero-order hold, telemetry rate == action rate, by construction.
 *   loopFOC() keeps running while blocked, so commutation never stalls.
 *
 * MODE_STREAM (sysID / logging only):
 *   Free-run telemetry at TICK_HZ, ignore action timing. Jitter allowed.
 *   Do NOT train on data from this mode.
 *
 * UNVERIFIED - see notes at bottom before flashing.
 * ===================================================================== */

#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>                        // separate library from base Simple FOC -- install via Library Manager
#include "encoders/mt6816/MagneticSensorMT6816.h"     // lives inside SimpleFOCDrivers, not SimpleFOC.h
#include <BluetoothSerial.h>
#include <Wire.h>
#include <WiFi.h>
#include <ArduinoOTA.h>   // pulls in Update.h itself, nothing else needed for that
#include "arduino_secrets.h"

/* ====================== CONFIG (all tunables live here) ============== */

// --- link / timing
#define MODE_LOCKSTEP      1        // 1 = RL lockstep, 0 = free-run stream
// TICK_HZ 100 -> 50 on 2026-08-11, from measurement rather than hope. A
// teleop capture gave host tick intervals of p50 8.9 ms / p95 28.9 ms /
// p99 35.5 ms, and 23% of ticks missed their action entirely. This link
// simply does not sustain 100 Hz lockstep; asking for it just guarantees a
// quarter of the ticks fail. 50 Hz (20 ms) sits above the p50 with real
// margin. Raise it again only if a --ping run says the link improved.
#define TICK_HZ            50       // control/action rate. See LATENCY NOTE.
#define ACTION_TIMEOUT_US  18000    // no action within this -> hold, then fail safe
#define MAX_HOLD_TICKS     5        // consecutive misses to tolerate before zeroing
#define BT_NAME            "RWP"

// --- WiFi OTA (firmware updates only -- normal operation stays on BT SPP)
// Bluetooth Classic SPP has no usable flow control for a raw byte stream
// like a firmware image on this core (tried it, bytes silently went
// missing mid-transfer -- see git history / chat log). WiFi + ArduinoOTA
// is the proven path instead: board joins WiFi ONLY when explicitly asked
// (from ST_IDLE), Arduino IDE / espota.py flash it like a normal network
// port, then it either reboots into the new image or times out and drops
// back to BT-only operation with the old firmware untouched.
#define WIFI_OTA_SSID          WIFI_SSID
#define WIFI_OTA_PASS          WIFI_PASSWORD
#define WIFI_OTA_HOSTNAME      "RWP"
#define WIFI_CONNECT_TIMEOUT_MS 15000   // give up joining WiFi after this long
#define WIFI_OTA_WAIT_MS        180000  // how long to sit waiting for a push before giving up

// --- actuation
// V_LIMIT_ABS_MAX is a hard ceiling regardless of battery state.
// RAISED 6.0 -> 12.0 on 2026-08-11. The old comment here claimed 6.0 was
// "the only number that's actually been validated" -- that was written
// before ../arduino was read, and it was simply wrong. rwp_v9_kickstart
// and rwp_spintest both run VOLT_LIMIT = 12.0f on this exact hardware and
// are the sketches that actually swing the thing up. Capping at 6 V was
// handing the plant half the torque it's known to tolerate, which is a
// large part of why everything felt feeble.
#define V_LIMIT_ABS_MAX    12.0f
#define V_PSU              11.1f    // 3S nominal, startup default before first VBAT read
#define MOTOR_POLE_PAIRS   7        // 2208 gimbal
// PHASE_RESISTANCE is kept for reference/twin-fitting only. It is NOT handed
// to motor.phase_resistance -- see the long note in setup() for why that
// changes the units of motor.move() out from under you.
#define PHASE_RESISTANCE   13.25f   // 26.5 ohm phase-to-phase / 2

// --- battery sense (dynamic voltage ceiling)
// Divider brings the 3S rail (up to ~12.6V) under the ESP32's 3.3V ADC
// input. The calibrated ESP32 millivolt API is used below, then multiplied by
// the physical 10 kOhm / 1 kOhm ratio.
#define PIN_VBAT           34       // ADC1 input-only pin, unaffected by BT radio use

// Older revisions used a volts-PER-ADC-COUNT slope, EMPIRICAL -- not derived from an
// assumed divider ratio. History on this constant, so the next round of
// drift doesn't repeat the same mistakes:
//   - v1: derived from an assumed 100k/27k divider. Read 4.56V against an
//     actual ~10V pack (2.19x off) -- wrong resistor assumption.
//   - v2: 0.0083f, the v1 slope scaled by that 2.19x error. Read a flat
//     10.00V against an actual 12.32-12.33V pack -- reference multimeter
//     reading was taken with USB tethered alongside the battery, which
//     likely wasn't sampling the same node the ADC divider sees on
//     battery-only power (USB VIN vs. true pack rail). STILL UNVERIFIED.
//   - v3 (current): 0.0083f * (12.325 / 10.00) = 0.01023f. Patches v2's
//     ratio error but inherits the same risk IF the raw ADC count itself
//     differs between USB-tethered and battery-only operation, not just
//     the multimeter reference. Don't trust this either.
// PROPER fix: calibrate over Bluetooth, not USB Serial. Board on battery
// only, no USB. Read `vbat` back live over the SPP link (already streamed
// in every telemetry packet -- `python rwp_link.py --port COMx --watch-vbat`
// once that flag exists) while multimetering the pack directly at the same
// moment. That's the only version of this calibration done in the actual
// operating condition. VBAT_DEBUG_PRINT below is left in for wiring
// sanity checks, not as the calibration method anymore.
#define VBAT_DIVIDER_RATIO 11.0f  // ID04: 10 kOhm / 1 kOhm divider
#define VBAT_DEBUG_PRINT   0        // USB-tethered raw-count sanity check only -- see note above

#define VBAT_HEADROOM      0.6f     // subtract from measured rail before using as ceiling (driver switching-loss margin)
#define VBAT_FILTER_ALPHA  0.05f    // slow LPF -- battery doesn't move at tick rate, this just kills ADC/switching noise

// --- pins
// VERIFIED 2026-08-11 against every working sketch in ../arduino (v13,
// v7_autoswingup, measure_j1, spintest, v9_kickstart all agree). The
// previous values here were guesses and TWO WERE WRONG: PWM_C was 27
// (should be 32) and EN was 14 (should be 33). A wrong EN pin means the
// DRV8313 was never enabled at all -- that's the "voltage commanded,
// wheel completely silent at any amplitude" symptom, fully explained.
#define PIN_PWM_A          25
#define PIN_PWM_B          26
#define PIN_PWM_C          32
#define PIN_EN             33
#define PIN_ENC_CS         5
#define PIN_ENC_CLK        18
#define PIN_ENC_MISO       19
#define PIN_ENC_MOSI       23

// --- FOC calibration
// FOC_AUTOCAL 1 = ignore the constants below, let initFOC() run its own
//                 alignment sweep, and PRINT what it finds over USB serial.
//             0 = trust the hardcoded values (what the working sketches do).
//
// Set to 1 on 2026-08-11 after teleop data showed 6.8 V held for 6 s
// producing ZERO wheel acceleration -- not a stiction problem, that's a
// torque-production problem, and misalignment scales torque by cos(error).
// The hardcoded pair below is dated 2026-07-26 and v9's own comment says it
// is VOID if the magnet or motor has been disturbed since. Rather than
// assume either way, measure it and compare.
//
// Flash with this at 1, open Serial Monitor at 115200, power cycle, and read
// the FOC line it prints. If zero_electric_angle comes back near 2.941 the
// old calibration is still good and the fault is elsewhere; if it's far off,
// paste the new number in below and set this back to 0.
// TEMPORARILY 1 (2026-08-11) for the magnet-slip test. Both this firmware
// AND the known-good rwp_spintest lose torque after a few seconds of real
// output and only recover on a power cycle -- two independent codebases
// failing identically means the fault is mechanical, not in either one.
// Leading suspect: the diametric magnet is slipping on the motor shaft, so
// the boot alignment is valid only until the motor produces enough torque
// to move it. Procedure: power cycle, note zero_electric_angle, run the
// motor until torque dies, power cycle, note it again. A stable number
// across boots exonerates the magnet; a wandering one convicts it.
#define FOC_AUTOCAL              1

// MEASURED 2026-08-11 by autocal on the actual current assembly.
// The old 2026-07-26 value of 2.941409 was off by 1.5965 rad = 91.5 deg
// ELECTRICAL. Torque scales as cos(alignment error), and cos(91.5 deg) =
// -0.026 -- so the motor was producing 2.6% of rated torque, with the sign
// REVERSED. That is the entire "motor doesn't move / responds really
// lightly" symptom: at 6.8 V it was making ~0.0014 Nm instead of ~0.053 Nm.
// Whatever was done to the magnet or motor mounting between those dates
// voided the old number exactly as v9's comment warned it would.
// Re-run with FOC_AUTOCAL 1 after ANY mechanical work on the rotor/encoder.
#define FOC_ZERO_ELECTRIC_ANGLE  4.537900f
#define FOC_SENSOR_DIRECTION     Direction::CCW   // autocal agreed: -1 = CCW

// --- IMU / filter
#define IMU_ADDR           0x68
#define GYRO_RANGE_DPS     1000     // +-500 railed during pump, keep 1000
#define ALPHA              0.99f    // experimentally validated. 0.95 = phase error.
#define ACCEL_LSB          8192.0f  // +-4g
#define GYRO_LSB           32.8f    // +-1000 dps

// Reject the accelerometer whenever total measured acceleration isn't ~1 g.
// The complementary filter assumes the accel is reading gravity and nothing
// else, which is only true when the arm isn't accelerating. During a swing-up
// it very much is: tangential and centripetal terms add vectorially to
// gravity, the "down" estimate swings wildly, and fusing it corrupts theta
// exactly during the fast motion you care most about. v9_kickstart gates on
// this (ACC_TRUST_BAND, 15%) and falls back to pure gyro integration when it
// fails; this firmware did not, which is a real data-quality bug for any
// high-acceleration manoeuvre. Matched.
#define ACC_TRUST_BAND     0.15f    // accept accel if | |a| - 1g | < 15%

// The active mapping is atan2(ay, ax), confirmed by the cardinal-pose bench
// sweep. Set IMU_DEBUG_PRINT to 1 if the sensor is remounted and repeat that
// sweep before changing the mapping or gyro sign.
#define IMU_DEBUG_PRINT    0

// --- reference values (NOT enforced by this firmware)
// The scripted swing-up (kick/pump/catch) was deleted 2026-08-11: the RL
// policy now owns the whole task, hang to upright, so the board no longer
// has an opinion about how to get there. Kept here because it's a real
// property of the plant and useful for reward shaping / episode
// termination on the Python side:
//   CATCH_ENVELOPE_RAD ~ the torque-limited band around upright where the
//   wheel can actually arrest a fall (kvt*V vs mgl*sin(psi)). Outside it,
//   no policy can hold -- it has to swing.
#define CATCH_ENVELOPE_RAD 0.150f   // ~8.6 deg, informational only

// --- ST_SYSID safety rails
// SYSID intentionally drives outside the catch envelope (that's the point --
// open-loop excitation for identifying J1/Jw/kvt/friction, no balance
// required). No angle gate: confirmed 2026-08-10 the pivot is free with no
// mechanical hard stop, so there's nothing an angle limit would protect --
// hang-position and through-180 excitation are legitimate sysID poses, not
// faults. Wheel speed is the one real hazard (motor/driver rating), so
// it's the only SYSID gate. STILL A PLACEHOLDER -- verify against your
// actual motor/driver rating before running unattended.
#define SYSID_WHEEL_VEL_LIMIT  300.0f  // rad/s

/* ====================== PROTOCOL ==================================== */
// TX  ESP32 -> PC   (30 B, packed LE)
//   u8 0xAA, u8 0x55, u8 state, u8 seq, u32 t_us,
//   f32 theta, f32 theta_dot, f32 wheel_vel,
//   f32 vbat, f32 v_applied,      <- NEW: for sysID / digital-twin fitting
//   u8 flags, u8 crc8
//     TX flags bit0 = a recent action reply was missed
//     TX flags bit1 = accel rejected this tick, theta is gyro-only integration
//                     (see ACC_TRUST_BAND). Not an error -- expected during
//                     fast swings -- but those samples have different noise
//                     characteristics, so a twin fit should know.
// RX  PC -> ESP32   (7 B, packed LE)
//   u8 0x5A, u8 0xA5, u8 seq, i16 action, u8 flags, u8 crc8
//     action: -1000..1000, mapped on-chip to +-(current dynamic voltage
//     ceiling), NOT a fixed constant -- see g_v_limit_now
//     flags bit0 = request reset/abort to ST_IDLE
//     flags bit1 = request entry to ST_SYSID (only honored from ST_IDLE)
//     flags bit2 = request WiFi OTA window (only honored from ST_IDLE)
//     flags bit3 = start RL episode -> ST_RL (only honored from ST_IDLE)
//
// vbat and v_applied both go out on every packet specifically so the sim
// fit isn't done against commanded voltage while the rail was sagging --
// v_applied is what actually reached the motor that tick.
//
// WiFi OTA (bit2 above): once triggered, the Bluetooth link goes quiet --
// no telemetry, no commands -- while the board joins WiFi and waits for
// ArduinoOTA. See handleWifiOTA(). This is NOT a byte protocol over
// SerialBT; flash it via Arduino IDE's Network Port or espota.py once it's
// joined (check your router / serial monitor for its IP). On success the
// board reboots into the new image and the BT link reconnects fresh. On
// timeout or a failed WiFi join it tears WiFi down and returns to ST_IDLE
// with the OLD firmware untouched -- BT telemetry resumes as normal.

#pragma pack(push, 1)
struct TxPacket {
  uint8_t  h0, h1, state, seq;
  uint32_t t_us;
  float    theta, theta_dot, wheel_vel;
  float    vbat, v_applied;
  uint8_t  flags, crc;
};
struct RxPacket {
  uint8_t  h0, h1, seq;
  int16_t  action;
  uint8_t  flags, crc;
};
#pragma pack(pop)

// ST_SYSID appended after ST_FAULT (not inserted mid-sequence) so existing
// numeric state values never shift -- keep it that way if you add more.
// Values are FROZEN -- old CSV logs are full of these numbers and must stay
// readable. 1/2/3 are retired (scripted kick/pump/catch, deleted 2026-08-11
// when the RL policy took over the full task) and are never entered now;
// their slots stay reserved rather than being reused or renumbered.
// 4 was ST_BALANCE. Same value, broader meaning: the policy now drives from
// ANY angle including hang, so "balance" undersold it. Append only.
enum State : uint8_t {
  ST_IDLE       = 0,
  ST_RETIRED_1  = 1,   // was ST_KICK
  ST_RETIRED_2  = 2,   // was ST_PUMP
  ST_RETIRED_3  = 3,   // was ST_CATCH
  ST_RL         = 4,   // was ST_BALANCE -- RL in control, hang to upright
  ST_FAULT      = 5,
  ST_SYSID      = 6
};

/* ====================== OBJECTS ===================================== */

BLDCMotor  motor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM driver(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_EN);

// Was a hand-guessed MagneticSensorSPIConfig_s -- wrong approach entirely.
// v13 (your known-good firmware) uses SimpleFOC's dedicated MT6816 class,
// which handles this chip's SPI quirks (angle register, parity bit, etc.)
// internally instead of guessing at a generic config struct. Matched here.
MagneticSensorMT6816 sensor(PIN_ENC_CS);
SPIClass vspi(VSPI);

BluetoothSerial SerialBT;

/* ====================== GLOBALS ===================================== */

static State    g_state = ST_IDLE;
static float    g_theta = 0.0f, g_theta_dot = 0.0f;
static float    g_action_v = 0.0f;
static uint8_t  g_seq = 0;
static uint32_t g_state_entry_ms = 0;
static uint32_t g_last_tick_us = 0;
static uint16_t g_timeouts = 0;
static const uint32_t TICK_US = 1000000UL / TICK_HZ;

// Gyro zero-rate bias. The 2026-08-11 bench log shows gz sitting at roughly
// -10 counts (~-0.3 deg/s) with the arm dead still -- small, but it is a DC
// term straight into an integrator. While the accel is trusted the filter
// bounds the resulting drift, but during untrusted stretches (exactly the
// fast-swing ones) theta integrates it freely. v9 measures and subtracts a
// bias; this didn't. Estimated continuously while parked in ST_IDLE.
static float    g_gyro_bias = 0.0f;
static bool     g_accel_trusted = true;     // reported in telemetry flags bit1

static float    g_vbat = V_PSU;             // seeded with nominal, overwritten by first real read
static float    g_v_limit_now = V_LIMIT_ABS_MAX;  // recomputed every tick from g_vbat

/* ====================== IMU ========================================= */

static void imuInit() {
  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x1B); Wire.write(0x10); Wire.endTransmission(); // gyro +-1000
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(); // accel +-4g
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // DLPF 44Hz
}

// Complementary filter. alpha = 0.99, validated. Fixed dt from TICK_US:
// in lockstep the tick period is deterministic, which is the whole point.
// Wrap an angle into [-pi, pi]. Loops rather than fmodf because the inputs
// here are always within a turn or two of range -- this costs at most a
// couple of iterations and avoids fmodf's sign-of-result subtleties.
static inline float wrapPi(float a) {
  while (a >  3.14159265f) a -= 6.28318531f;
  while (a < -3.14159265f) a += 6.28318531f;
  return a;
}

static void imuUpdate(float dt) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x3B); Wire.endTransmission(false);
  Wire.requestFrom(IMU_ADDR, 14, true);
  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();                     // temp, discard
  Wire.read(); Wire.read();                     // gx, unused -- swing plane is X-Y, not X-Z, see below
  int16_t gy = Wire.read() << 8 | Wire.read();  // unused, kept for the debug print
  int16_t gz = Wire.read() << 8 | Wire.read();

  // AXIS MAPPING -- fixed 2026-08-10 from bench data, not a guess this time:
  // held the arm at 12/3/6/9 o'clock (+ a repeat of 9), logged raw ax/ay/az
  // at each. ax flips sign with a ~2g swing (dominant axis), ay also flips
  // sign with a smaller swing, az stays same-sign/roughly constant (out of
  // plane, residual wobble is just hand-hold imprecision). All 5 poses read
  // ~0.99-1.01g magnitude (real gravity, no scale error), and atan2(ay,ax)
  // at the four cardinal poses lands within ~2-4 deg of 0/90/180/270,
  // spacing summing to 359.99 deg. Swing plane is X-Y, not X-Z.
  //
  // gyro axis: rotation about Z is what should track an X-Y-plane angle
  // (right-hand rule), so this reads gz instead of the old gx.
  //
  // SIGN VERIFIED 2026-08-11 by a full hand-rotation 12->3->6->9->12 with
  // IMU_DEBUG_PRINT on. acc_angle sweeps 0 -> +88 -> +175 -> (wrap) -> -90
  // -> 0, i.e. it INCREASES going clockwise. gz was negative through every
  // one of those segments, and flipped positive on the one accidental
  // reverse (overshoot at 6-o'clock, acc_angle -60 -> -69). 5/5 segments
  // opposite. So raw gz runs backwards vs. this angle convention and gets
  // negated here. Magnitudes also cross-check: peak |gz| ~3900 counts
  // /32.8 = ~119 deg/s against a hand sweep covering ~90 deg in ~0.6-1 s.
  const float ax_g = (float)ax / ACCEL_LSB;
  const float ay_g = (float)ay / ACCEL_LSB;
  const float az_g = (float)az / ACCEL_LSB;

  // Is the accelerometer currently measuring gravity alone?
  const float amag = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
  g_accel_trusted = fabsf(amag - 1.0f) < ACC_TRUST_BAND;

  float acc_angle = atan2f(ay_g, ax_g);

  // Gyro, sign-corrected, minus the running zero-rate bias estimate. The
  // bias is only refined while parked in ST_IDLE and only from samples that
  // are already near the current estimate -- so a hand-nudge or a running
  // episode can't poison it, and it costs nothing at tick rate (no blocking
  // calibration pass at boot).
  const float raw_rate = -((float)gz / GYRO_LSB) * 0.017453292f;  // deg/s -> rad/s, negated per above
  if (g_state == ST_IDLE && fabsf(raw_rate - g_gyro_bias) < 0.10f) {
    g_gyro_bias += 0.001f * (raw_rate - g_gyro_bias);
  }
  float gyro_rate = raw_rate - g_gyro_bias;

  // Complementary filter, written as predict-then-correct so the accel
  // term is applied to the WRAPPED ERROR rather than to a raw angle.
  //
  // The old form -- ALPHA*(theta + rate*dt) + (1-ALPHA)*acc_angle -- blends
  // the two angles numerically, which is wrong at the +-pi seam: with
  // theta = +179 deg and acc_angle = -179 deg (2 deg apart physically) it
  // averages toward 0, i.e. swings the estimate a half turn the wrong way.
  // Verified present in the 2026-08-11 rotation log, where acc_angle jumps
  // +175 -> -173 crossing the hang position. Upright is 0 here so balancing
  // never saw it, but sysID excitation from hang sits right on the seam.
  float theta_pred = g_theta + gyro_rate * dt;
  if (g_accel_trusted) {
    float err = wrapPi(acc_angle - theta_pred);        // shortest way round
    g_theta   = wrapPi(theta_pred + (1.0f - ALPHA) * err);
  } else {
    g_theta   = wrapPi(theta_pred);                    // gyro only, accel is lying
  }
  g_theta_dot = gyro_rate;

#if IMU_DEBUG_PRINT
  static uint32_t lastImuPrint = 0;
  if (millis() - lastImuPrint > 300) {
    lastImuPrint = millis();
    Serial.printf("[IMU CAL] ax=%6d ay=%6d az=%6d gy=%6d gz=%6d  acc_angle=%7.2fdeg  theta=%7.2fdeg  -- rotate 12->3 and check gz sign vs acc_angle direction\n",
                  ax, ay, az, gy, gz, acc_angle * 57.29578f, g_theta * 57.29578f);
    // NOTE: gz above is the RAW register value, still un-negated -- the sign
    // correction is applied to gyro_rate, not to this print. Keep it that way
    // if you ever re-run the calibration, or the check inverts on itself.
  }
#endif
}

/* ====================== BATTERY ======================================= */

static float readVbatRaw() {
  return analogReadMilliVolts(PIN_VBAT) * 0.001f * VBAT_DIVIDER_RATIO;
}

static void vbatInit() {
  analogReadResolution(12);
#if defined(ADC_11db)
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
#elif defined(ADC_ATTEN_DB_11)
  analogSetPinAttenuation(PIN_VBAT, ADC_ATTEN_DB_11);
#endif
  // seed the filter from a real reading, not the nominal default, so the
  // very first tick's voltage_limit isn't a guess
  for (int i = 0; i < 8; i++) g_vbat = readVbatRaw();  // let a few samples settle
}

// Slow low-pass (alpha=0.05): kills ADC/switching noise, doesn't need to
// track fast -- actual pack voltage doesn't move at tick rate.
static void vbatUpdate() {
  float sample = readVbatRaw();
  g_vbat = VBAT_FILTER_ALPHA * sample + (1.0f - VBAT_FILTER_ALPHA) * g_vbat;
  g_v_limit_now = fminf(V_LIMIT_ABS_MAX, fmaxf(0.0f, g_vbat - VBAT_HEADROOM));

#if VBAT_DEBUG_PRINT
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    int raw = analogRead(PIN_VBAT);
    Serial.printf("[VBAT CAL] raw=%d  calibrated=%.3fV  filtered=%.3fV  -- read pack voltage on a multimeter NOW\n",
                  raw, analogReadMilliVolts(PIN_VBAT) * 0.001f * VBAT_DIVIDER_RATIO, g_vbat);
  }
#endif
}

/* ====================== LINK ======================================== */

static uint8_t crc8(const uint8_t* p, size_t n) {
  uint8_t c = 0x00;
  for (size_t i = 0; i < n; i++) {
    c ^= p[i];
    for (uint8_t b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static void sendTelemetry() {
  TxPacket t;
  t.h0 = 0xAA; t.h1 = 0x55;
  t.state = (uint8_t)g_state;
  t.seq = g_seq;
  t.t_us = micros();
  t.theta = g_theta;
  t.theta_dot = g_theta_dot;
  t.wheel_vel = motor.shaft_velocity;
  t.vbat = g_vbat;
  t.v_applied = g_action_v;   // volts actually commanded to motor.move() last tick
  // bit0 = we've missed at least one action reply recently
  // bit1 = accel was rejected this tick, theta is gyro-only (see ACC_TRUST_BAND).
  //        Worth logging: those samples have unbounded drift rather than
  //        accel-corrected absolute angle, so a twin fit should weight them
  //        differently -- or at least know they exist.
  t.flags = ((g_timeouts > 0) ? 0x01 : 0x00) | (g_accel_trusted ? 0x00 : 0x02);
  t.crc = crc8((uint8_t*)&t, sizeof(TxPacket) - 1);
  SerialBT.write((uint8_t*)&t, sizeof(TxPacket));
}

// Non-blocking: drains any complete, CRC-valid RxPacket sitting in the
// buffer and acts on control flags only (ignores seq / action). Used from
// states that don't lockstep (IDLE/KICK/PUMP/CATCH) so Python can still
// request a transition -- e.g. into ST_SYSID -- without the scripted state
// machine having to block waiting for a reply it doesn't otherwise need.
static void pollCommands() {
  static uint8_t buf[sizeof(RxPacket)];
  static uint8_t n = 0;
  while (SerialBT.available()) {
    uint8_t b = SerialBT.read();
    if (n == 0 && b != 0x5A) continue;
    if (n == 1 && b != 0xA5) { n = 0; continue; }
    buf[n++] = b;
    if (n == sizeof(RxPacket)) {
      RxPacket* r = (RxPacket*)buf;
      if (r->crc == crc8(buf, sizeof(RxPacket) - 1)) {
        if (r->flags & 0x01) enter(ST_IDLE);
        if ((r->flags & 0x02) && g_state == ST_IDLE) enter(ST_SYSID);
        if ((r->flags & 0x04) && g_state == ST_IDLE) { handleWifiOTA(); n = 0; return; }
        // bit3 = start an RL episode. Only from ST_IDLE, so a fault has to be
        // explicitly cleared (bit0) first -- you don't get to resume driving
        // out of ST_FAULT by accident.
        if ((r->flags & 0x08) && g_state == ST_IDLE) enter(ST_RL);
      }
      n = 0;
    }
  }
}

// ---------------- OTA (WiFi, ArduinoOTA) --------------------------------
// Entered only from ST_IDLE via RxPacket flags bit2 (see pollCommands()).
// Blocking: normal BT telemetry/control stops entirely while this runs.
// Success doesn't return (reboots into the new image); failure/timeout
// tears WiFi down and returns to ST_IDLE with the OLD firmware untouched,
// BT resumes as normal.
static void handleWifiOTA() {
  motor.disable();  // no reason to hold torque during an update window that can run minutes

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_OTA_SSID, WIFI_OTA_PASS);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) {
    delay(100);
    yield();
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_OFF);   // give up cleanly, don't leave the radio half-on
    return;
  }

  ArduinoOTA.setHostname(WIFI_OTA_HOSTNAME);
  ArduinoOTA.onEnd([]() {
    // library applies the update before this fires; make the reboot
    // explicit instead of assuming the library does it for you
    delay(200);
    ESP.restart();
  });
  ArduinoOTA.begin();

  uint32_t waitStart = millis();
  while (millis() - waitStart < WIFI_OTA_WAIT_MS) {
    ArduinoOTA.handle();   // blocks internally for the duration of an actual
                            // flash; returns quickly the rest of the time
    delay(5);
    yield();
  }

  // nothing arrived within the window -- give up, go back to BT-only
  WiFi.mode(WIFI_OFF);
}

// Blocks until a valid action for the current seq arrives, or timeout.
// Keeps commutating while it waits -- loopFOC() must never stall.
static bool awaitAction(float* out_volts) {
  uint32_t t0 = micros();
  uint8_t buf[sizeof(RxPacket)];
  uint8_t n = 0;

  while ((uint32_t)(micros() - t0) < ACTION_TIMEOUT_US) {
    motor.loopFOC();                       // required even here
    while (SerialBT.available()) {
      uint8_t b = SerialBT.read();
      if (n == 0 && b != 0x5A) continue;   // resync on header
      if (n == 1 && b != 0xA5) { n = 0; continue; }
      buf[n++] = b;
      if (n == sizeof(RxPacket)) {
        RxPacket* r = (RxPacket*)buf;
        if (r->crc == crc8(buf, sizeof(RxPacket) - 1) && r->seq == g_seq) {
          if (r->flags & 0x01) g_state = ST_IDLE;
          float a = (float)constrain(r->action, -1000, 1000) / 1000.0f;
          *out_volts = a * g_v_limit_now;  // normalized -> volts, against the CURRENT
                                            // dynamic ceiling, not a fixed constant --
                                            // same normalized action means different
                                            // real volts as the battery drains, see README
          return true;
        }
        n = 0;                             // bad packet, resync
      }
    }
  }
  return false;
}

/* ====================== STATE MACHINE =============================== */

// Driver stays DISABLED unless we're in a state that actually drives the
// wheel. This mirrors the working sketches (disable() right after init,
// enable() only on arm) -- the RL firmware previously never called
// enable() at all, so motor.move() had nothing to act on.
static void enter(State s) {
  g_state = s;
  g_state_entry_ms = millis();

  const bool drives = (s == ST_RL || s == ST_SYSID);
  if (drives) {
    motor.enable();
  } else {                 // ST_IDLE / ST_FAULT / retired states
    motor.move(0.0f);      // command zero before cutting the gate drives
    motor.disable();
  }
}

// scriptedControl() is GONE (deleted 2026-08-11). It implemented a kick /
// energy-pump / catch swing-up that (a) nothing ever triggered -- no code
// path called enter(ST_KICK), so it never ran once -- and (b) used the two
// exact approaches ../arduino/rwp_v9_kickstart's own header documents as
// having failed on this hardware: a single DC kick pulse (deflects ~10 deg
// and stops) and pure sign(psi_dot) bang-bang pumping (can add energy but
// never remove it, so it overshoots forever).
//
// Rather than port v9's working versions, the policy now owns the entire
// task -- hang to upright -- because that's the architecture: the ESP32 is
// a sensor/actuator shim with no opinion about strategy. If a scripted
// swing-up is ever wanted again, port v9's square-wave kick at omega_n and
// its energy regulator, NOT the placeholders that used to live here.

/* ====================== SETUP ======================================= */

void setup() {
  Serial.begin(115200);

  // No manual pinMode/digitalWrite on PIN_EN -- none of the working
  // sketches do that, BLDCDriver3PWM owns the enable line itself.

  vspi.begin(PIN_ENC_CLK, PIN_ENC_MISO, PIN_ENC_MOSI, PIN_ENC_CS);  // explicit pins, was a bare begin()
  sensor.init(&vspi);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = V_PSU;   // startup default, overwritten each tick once VBAT is live
  driver.voltage_limit = V_LIMIT_ABS_MAX;  // was never set at all -- v9/spintest both set this
                                            // explicitly; leaving it unset means the driver's own
                                            // clamp defaults off voltage_power_supply instead
  driver.init();
  motor.linkDriver(&driver);

  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = V_LIMIT_ABS_MAX; // startup default, overwritten each tick
  motor.LPF_velocity.Tf = 0.01f;         // v9 sets this, we didn't -- SimpleFOC's default is
                                          // 0.005, i.e. half the smoothing. shaft_velocity is
                                          // both an RL observation and a twin-fit signal, so
                                          // match the config that produced usable data.

  // motor.phase_resistance is deliberately NOT set. This is the subtle one.
  // In SimpleFOC's BLDCMotor::move(), torque+voltage mode branches on it:
  //     if (!_isset(phase_resistance)) voltage.q = target;              // target is VOLTS
  //     else voltage.q = target * phase_resistance + voltage_bemf;      // target is AMPS
  // Setting it silently redefines the units of everything downstream, so
  // move(4.8) stopped meaning "4.8 volts" and started meaning "4.8 amps"
  // -- which then gets squashed by current_limit (2.0 A by default) and
  // voltage_limit on the way out. Telemetry's v_applied said "volts" while
  // the library read amps. None of the working sketches (v9, v13,
  // spintest) set phase_resistance; they command volts directly. Matched.
  motor.useMonitoring(Serial);      // NOT SimpleFOCDebug::enable() -- crashes calibration

#if FOC_AUTOCAL
  // Leave sensor_direction / zero_electric_angle unset so initFOC() runs its
  // own alignment. The wheel must be FREE TO TURN during this -- it spins the
  // motor deliberately to find the electrical zero.
  Serial.println("FOC_AUTOCAL on -- running alignment, keep the wheel free...");
#else
  // Setting these BEFORE initFOC() makes it skip the alignment sweep.
  motor.sensor_direction = FOC_SENSOR_DIRECTION;
  motor.zero_electric_angle = FOC_ZERO_ELECTRIC_ANGLE;
#endif

  motor.init();
  bool foc_ok = motor.initFOC();    // WAS discarded entirely -- if this silently fails,
                                     // motor.move() commands go out and produce nothing,
                                     // exactly the "voltage commanded, wheel dead silent"
                                     // symptom that's been chased for a while now.
  // THE line to read. Compare zero_electric_angle against the hardcoded
  // 2.941409: a large disagreement means that constant is stale and was
  // silently costing you most of your torque (torque ~ cos(alignment error)).
  Serial.printf("\n=== FOC RESULT ===\n  ok                 : %d\n"
                 "  sensor_direction   : %d   (1 = CW, -1 = CCW)\n"
                 "  zero_electric_angle: %.6f  rad\n"
                 "  hardcoded was      : %.6f  rad   (delta %.6f)\n"
                 "==================\n\n",
                 (int)foc_ok, (int)motor.sensor_direction,
                 motor.zero_electric_angle, (double)FOC_ZERO_ELECTRIC_ANGLE,
                 motor.zero_electric_angle - (double)FOC_ZERO_ELECTRIC_ANGLE);

  if (!foc_ok) {
    Serial.println("FATAL: motor.initFOC() failed -- calibration did not complete. "
                    "Booting straight to ST_FAULT; no torque commands will be honored "
                    "until this is understood (see v13's hardcoded sensor_direction / "
                    "zero_electric_angle -- auto-calibration may not be reliable on "
                    "this motor/magnet/encoder combo).");
  }

  imuInit();
  vbatInit();
  SerialBT.begin(BT_NAME);

  g_last_tick_us = micros();
  enter(foc_ok ? ST_IDLE : ST_FAULT);
}

/* ====================== LOOP ======================================== */

void loop() {
  motor.loopFOC();

  if ((uint32_t)(micros() - g_last_tick_us) < TICK_US) return;
  g_last_tick_us += TICK_US;

  const float dt = 1.0f / (float)TICK_HZ;
  imuUpdate(dt);
  vbatUpdate();                            // refreshes g_vbat + g_v_limit_now
  motor.voltage_limit = g_v_limit_now;
  driver.voltage_power_supply = g_vbat;    // keeps SimpleFOC's duty-cycle calc honest against the real rail
  if (driver.voltage_limit > g_vbat) driver.voltage_limit = g_vbat;   // v9's applySupplyVoltage does this
                                                                       // too -- don't leave the driver's own
                                                                       // clamp above the rail it's switching

  // Hard safety. Wheel overspeed is now the ONLY angle-independent gate,
  // and it applies to both driving states.
  //
  // The old "BALANCE outside 2x catch envelope -> FAULT" check is gone: it
  // encoded the assumption that leaving the envelope means the policy lost
  // control. That was true when a scripted swing-up handed over inside the
  // envelope, but the policy now starts from hang and has to traverse the
  // whole range on purpose. Faulting on angle would abort every episode at
  // the first tick. Nothing to protect anyway -- the pivot is free, no hard
  // stop (confirmed 2026-08-10), so an angle by itself can't damage
  // anything. Wheel speed can.
  if ((g_state == ST_RL || g_state == ST_SYSID) &&
      fabsf(motor.shaft_velocity) > SYSID_WHEEL_VEL_LIMIT) {
    enter(ST_FAULT);
    g_action_v = 0.0f;
  }

  if (g_state == ST_RL || g_state == ST_SYSID) {
#if MODE_LOCKSTEP
    sendTelemetry();
    float v;
    if (awaitAction(&v)) {
      g_action_v = v;
      g_timeouts = 0;
    } else {
      // HOLD the previous action rather than slamming to 0 V. Measured
      // 2026-08-11: 23% of ticks time out on this link (host tick interval
      // p50 8.9 ms but p95 28.9 ms -- the tail blows straight past
      // ACTION_TIMEOUT_US). Zeroing on each of those chopped the motor with
      // a ~23% duty random square wave, which both robbed real torque and
      // injected excitation correlated with Bluetooth jitter -- poison for
      // a sysID fit. Zero-order hold is also just the correct assumption for
      // a missed sample. Still bounded: after MAX_HOLD_TICKS consecutive
      // misses we give up and zero, so a genuinely dead link stops the motor.
      g_timeouts++;
      if (g_timeouts > MAX_HOLD_TICKS) g_action_v = 0.0f;
      // RL: a stalled link means the policy is no longer closing the loop --
      // latch FAULT so the motor doesn't keep running open-loop unsupervised,
      // and so the episode is unambiguously marked invalid for training.
      // SYSID: there's no controller to destabilize, and the wheel-speed
      // limit above is checked every tick regardless of link health -- so a
      // missed reply just means "hold at zero volts this tick," not "abort
      // the whole run." A single Bluetooth hiccup (the earlier --ping p95
      // numbers said these happen) shouldn't nuke an entire sysID capture.
      if (g_state == ST_RL && g_timeouts > MAX_HOLD_TICKS) enter(ST_FAULT);
    }
#else
    sendTelemetry();                // free-run, whatever action last landed
#endif
  } else {
    // ST_IDLE / ST_FAULT: motor is disabled, nothing to compute. Just keep
    // streaming telemetry (Python still wants to see theta settle to hang
    // between episodes) and listen for a request to enter RL/SYSID/OTA.
    pollCommands();
    g_action_v = 0.0f;
    sendTelemetry();
  }

  g_seq++;
  motor.move(constrain(g_action_v, -g_v_limit_now, g_v_limit_now));
}

/* =====================================================================
 * UNVERIFIED / VERIFY BEFORE FLASHING
 *  - MT6816 sensor: FIXED (matched to v13) -- was a hand-guessed
 *    MagneticSensorSPIConfig_s, now MagneticSensorMT6816(PIN_ENC_CS), same
 *    class v13 actually uses. Prime suspect for the "voltage commanded,
 *    wheel dead silent at any amplitude" symptom -- untested since the fix,
 *    verify wheel_vel actually moves before trusting anything past this.
 *  - IMU accel axis mapping: FIXED (2026-08-10) from 5-pose bench data
 *    (12/3/6/9 o'clock + a repeat). Now atan2(ay, ax), was atan2(ax, az).
 *    Spacing across the 4 cardinal poses summed to 359.99 deg -- solid.
 *  - IMU gyro axis: switched to gz (was gx) to match the X-Y swing plane
 *    the accel data revealed. SIGN NOW VERIFIED (2026-08-11) via a full
 *    12->3->6->9->12 hand rotation: raw gz runs opposite to increasing
 *    acc_angle in 5/5 segments, so gyro_rate is negated in imuUpdate().
 *    Re-check this if the IMU is ever remounted in a different orientation.
 *  - PIN_* assignments: FIXED 2026-08-11, cross-checked against all five
 *    working sketches in ../arduino, which unanimously agree. Two were
 *    wrong: PWM_C 27->32 and EN 14->33. The bad EN pin meant the DRV8313
 *    enable line was never driven -- root cause of the silent motor.
 *    PIN_VBAT 34 was already correct (matches v13/spintest/v7).
 *  - motor.enable() is now driven by enter(): on for KICK/PUMP/CATCH/
 *    BALANCE/SYSID, off for IDLE/FAULT. Previously never called at all.
 *  - FOC calibration: RESOLVED 2026-08-11. Was hardcoded to v9's
 *    zero_electric_angle 2.941409 (dated 2026-07-26); autocal on the
 *    current assembly measured 4.537900, i.e. 91.5 deg electrical out.
 *    cos(91.5 deg) = -0.026, so the motor had been making 2.6% of rated
 *    torque with the sign reversed -- the root cause of every "motor won't
 *    move" symptom chased that day. Now hardcoded to the measured value.
 *    Set FOC_AUTOCAL 1 and re-measure after ANY work on the rotor, magnet
 *    or encoder mounting; do not carry an old number across a rebuild.
 *  - Battery conversion: calibrated ESP32 millivolts times the physical 11:1 divider
 *    procedure in the config block. First bring-up read 4.56V against an
 *    actual ~10V pack -- do the real calibration, don't just trust the
 *    stopgap default.
 *  - SYSID_WHEEL_VEL_LIMIT: 300 rad/s is still a placeholder, not verified
 *    against your actual motor/driver rating. It is now the ONLY hard
 *    safety limit besides link-loss, and it guards ST_RL as well as
 *    ST_SYSID -- so it is worth getting right rather than leaving at a
 *    guess. No angle limit anywhere: pivot confirmed free/no hard stop.
 *  - RESOLVED 2026-08-11: the "nothing ever enters ST_KICK" gap is gone
 *    because the scripted swing-up itself is gone. Python starts an
 *    episode with RxPacket flags bit3 (ST_IDLE -> ST_RL) and the policy
 *    drives from hang. Retired state values 1/2/3 are reserved, not reused.
 *  - IMU zero: v13/v9 capture psi_offset from the hanging rest position on
 *    every ARM, so upright is exactly 0 by geometry. This firmware does
 *    NOT -- it uses raw atan2(ay, ax), and the 2026-08-11 bench data shows
 *    hang reads 178.2 deg rather than 180, i.e. theta = 0 is about 1.8 deg
 *    off true upright. Constant bias, harmless for sysID, but it will bias
 *    an RL reward that's symmetric about theta = 0. Port the hang-capture
 *    if that matters.
 *  - OTA (handleWifiOTA()): WIFI_OTA_SSID/WIFI_OTA_PASS above are filled in
 *    with real credentials now -- this is plaintext in source, fine for a
 *    home network but don't treat this file as shareable as-is. Also
 *    brand new / untested end to end (the
 *    earlier Bluetooth-raw-stream version was scrapped after real bytes
 *    went missing mid-transfer on real hardware -- see chat history if
 *    you want the postmortem). motor.disable() assumes BLDCMotor has that
 *    method in your SimpleFOC version (>=2.3.5 per earlier notes should be
 *    fine, confirm it compiles). Test with a trivial no-op change first.
 *    If it fails or times out the old firmware keeps running untouched,
 *    but this is new code, hasn't been run once yet. USB is still the
 *    fallback if WiFi OTA also turns out to be unreliable on your network.
 *
 * DYNAMIC VOLTAGE CEILING: g_v_limit_now = clamp(vbat - headroom, 0,
 * V_LIMIT_ABS_MAX), recomputed every tick, applied to both the actuation
 * clamp and the normalized-action-to-volts mapping. This fixes tick-to-
 * tick saturation as the battery sags under load, but it does NOT make
 * the action space stationary across a whole session -- as vbat drifts
 * down over the discharge curve, the same normalized action still means
 * fewer real volts at the end of a run than the start. vbat is logged in
 * every telemetry packet specifically so a policy (or the twin-fitting
 * process) can account for that if it matters at your training horizon.
 *
 * SYSID / DIGITAL-TWIN NOTE: v_applied in each telemetry packet is the
 * voltage that was actually commanded during the PREVIOUS tick interval
 * (i.e. it's causally paired with the theta/theta_dot in the SAME
 * packet, which were sampled at the end of that interval) -- this holds
 * for both lockstep paths (ST_RL and ST_SYSID), which are now the only
 * states that ever apply a nonzero voltage. The old caveat about the
 * scripted KICK/PUMP/CATCH branch being one sample out of phase no longer
 * applies -- those states are deleted, and ST_IDLE/ST_FAULT hold a hard
 * zero. So every nonzero v_applied in a log follows the same convention,
 * and no per-state realignment is needed before fitting.
 *
 * theta is WRAPPED to [-pi, pi] (0 = upright, +-pi = hanging). The filter
 * itself now handles the seam correctly (see imuUpdate), but the reported
 * VALUE still jumps +pi -> -pi whenever the arm swings through hang. That
 * is not a glitch, it's the representation -- np.unwrap() the theta column
 * before differentiating or fitting anything against it, or a single
 * 2*pi step will dominate your residuals. theta_dot is the raw gyro rate
 * and is continuous across the seam, so it needs no such treatment.
 *
 * LATENCY NOTE: TICK_HZ=100 assumes SPP round-trip under 10 ms. Measure
 * actual RTT with the Python client's --ping mode before trusting it.
 * If RTT lands at 20-30 ms (plausible on SPP), your action rate ceiling
 * is 30-50 Hz, and balancing an RWP inside a +-8.6 deg envelope at 40 Hz
 * is not obviously feasible. Measure first, then decide whether the RL
 * policy needs to run on-chip with Python only doing the training.
 * ===================================================================== */
