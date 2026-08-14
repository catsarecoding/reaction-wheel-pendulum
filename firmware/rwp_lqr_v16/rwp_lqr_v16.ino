/* =====================================================================
 * RWP -- LQR BALANCE  [v16]
 * ESP32-WROOM-32E | SimpleFOC Mini (DRV8313) | 2208 80KV | MT6816 (VSPI)
 * MPU6050 (I2C) | Bluetooth Classic SPP | 3S
 *
 * Direct-voltage LQR about upright with one-shot swing-up from hanging.
 * Send ZERO while the arm hangs still. Then send START to run the tuned
 * one-shot swing-up, catch into LQR, and balance. ARM is kept as the direct
 * LQR-only command for the rare case where the arm is already held upright.
 *
 * WHAT CHANGED VS v9/v4_LQR, AND WHY IT MATTERS
 *
 *  1. GYRO SIGN IS NEGATED. This is the big one. A full 12->3->6->9->12
 *     hand rotation on 2026-08-11 showed raw gz running OPPOSITE to
 *     increasing acc_angle in 5 of 5 segments, including the accidental
 *     reversal at 6 o'clock where gz flipped with it. v9 and v4_LQR feed
 *     +g.gyro.z straight in. If that sign was wrong there, then K_psidot
 *     was not damping the pendulum, it was driving it over -- and no
 *     amount of gain tuning fixes a sign error in the derivative term.
 *     That is a candidate explanation for why this rig has never balanced.
 *     VERIFY on the bench before trusting it (see PSIDOT CHECK below).
 *
 *  2. ACCEL IS GATED ON TRUST. The complementary filter assumes the
 *     accelerometer reads gravity alone. While balancing it mostly does;
 *     during a save it does not, because tangential/centripetal terms add
 *     vectorially and "down" swings around. v9 gates this and falls back
 *     to pure gyro; that behaviour is kept here.
 *
 *  3. FILTER IS WRAP-SAFE. Blending raw angles breaks at the +-pi seam.
 *     Written predict-then-correct so the accel term acts on the WRAPPED
 *     ERROR. Irrelevant at upright (psi ~ 0), load-bearing at hang.
 *
 *  4. GYRO BIAS IS MEASURED. Resting gz sits ~-0.3 deg/s. Small, but it
 *     is a DC term into an integrator. Captured during the hang zero.
 *
 *  5. PINS AND FOC CALIBRATION corrected -- see the config block.
 *
 * PSIDOT CHECK, DO THIS FIRST, IT TAKES 20 SECONDS:
 *   Power on, don't ARM. Send  T  repeatedly (or watch DBG) while you tip
 *   the arm by hand toward 3 o'clock. psi should INCREASE and psidot
 *   should read POSITIVE at the same time. If psidot is negative while
 *   psi rises, flip GYRO_SIGN below to +1 and re-check. Getting this
 *   wrong guarantees the controller fights you.
 *
 * PLANT (unresolved, see note): J1 4.946e-3 or 1.458e-3, MGL 0.1356,
 * Jw 2.94e-4. The gains below came from the 4.946e-3 solve.
 * ===================================================================== */

#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include "encoders/mt6816/MagneticSensorMT6816.h"
#include <Wire.h>
#include <BluetoothSerial.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include "arduino_secrets.h"

/* ====================== PINS (verified 2026-08-11) =================== */
// Cross-checked against v13/v9/v7/spintest/measure_j1 -- all five agree.
#define PIN_FOC_IN1   25
#define PIN_FOC_IN2   26
#define PIN_FOC_IN3   32
#define PIN_FOC_EN    33
#define PIN_ENC_CLK   18
#define PIN_ENC_MISO  19
#define PIN_ENC_MOSI  23
#define PIN_ENC_CS     5
#define PIN_IMU_SDA   21
#define PIN_IMU_SCL   22
#define PIN_VBAT      34

/* ====================== FOC CALIBRATION ============================== */
// FOC_AUTOCAL 1 = let initFOC() measure alignment and print it.
//             0 = use the constants below.
//
// 2026-08-11: autocal measured zero_electric_angle 4.5379 against the
// hardcoded 2.9414 from 2026-07-26 -- 91.5 deg electrical out. Torque
// scales as cos(error), cos(91.5deg) = -0.026, so the motor had been making
// 2.6% of rated torque with the sign reversed.
//
// OPEN ISSUE: after that fix the motor produced real torque for a few
// seconds and then lost it, recovering only on a power cycle -- and the
// known-good rwp_spintest does the same. Two independent codebases failing
// identically means it is mechanical. Prime suspect is the diametric magnet
// slipping on the shaft, which would also explain the 91.5 deg drift since
// July. RESOLVE THAT BEFORE EXPECTING THIS TO BALANCE: a controller cannot
// stabilise a plant whose actuator quits after five seconds.
#define FOC_AUTOCAL              1
#define FOC_ZERO_ELECTRIC_ANGLE  4.537900f
#define FOC_SENSOR_DIRECTION     Direction::CCW

/* ====================== IMU ========================================== */
#define IMU_ADDR        0x68
#define ACCEL_LSB       8192.0f   // +-4g
#define GYRO_LSB        32.8f     // +-1000 dps
// +-1000 dps deliberately, not v9's +-500: v9's own comment notes gyro
// railing during energetic motion, and a railed rate estimate is worse than
// a slightly coarser one.

// GYRO_SIGN -1 per the 2026-08-11 rotation test (see header). If the PSIDOT
// CHECK says otherwise on your bench, change it HERE and nowhere else.
#define GYRO_SIGN       -1.0f

#define COMP_ALPHA      0.99f     // filter weight on the gyro-integrated estimate
#define ACC_TRUST_BAND  0.15f     // accept accel while | |a| - 1g | < 15%

/* ====================== CONTROL ====================================== */
#define LOOP_PERIOD_US  5000      // 200 Hz. Local loop, no radio in the path.
#define VOLT_LIMIT      12.0f     // v9/spintest both run 12 V on this hardware

// CONTROL_SIGN maps "positive u" to "torque that pushes psi negative".
// v9 has +1 "confirmed on the bench" -- but that was confirmed with a gyro
// sign that is probably inverted and a FOC calibration that was 91.5 deg
// out, so treat it as unverified. If the arm is driven OVER instead of
// caught, this is the first thing to flip.
#define CONTROL_SIGN    1.0f

// LQR gains: solve_continuous_are on the linearised plant, Q=diag(100,1,0.01),
// R=1, for J1 = 4.946e-3. Runtime-tunable over BT (LP/LD/LW) and persistable
// (SAVE). Ratio K_psi/K_psidot ~ 7.2 is the damping balance -- if you tune
// by hand, moving them together preserves it.
float K_psi    = -93.5109f;
float K_psidot = -12.9825f;
float K_wheel  =  -0.238808f;
float lqrStep  =   0.5f;    // nudge size for bare LP/LD/LW

// Slow integral trim on wheel speed. A persistent wheel drift means the
// commanded upright is not the true balance point (CoM offset, bearing
// friction asymmetry); this walks psi_trim until the wheel stops running away.
float TRIM_K = 2.0e-4f;
const float TRIM_MAX = 0.10f;
bool  trim_enabled = true;

/* ====================== SAFETY ======================================= */
#define ARM_PSI_MAX_RAD   0.245f   // must be held this close to upright to ARM
#define ARM_PSIDOT_MAX    0.30f    // and this still
#define FALL_OUT_RAD      0.65f    // beyond this, we have lost it -- disarm
#define CATCH_RECOVERY_MS 2500     // brief wider LQR window just after swing catch
#define SWING_TIMEOUT_MS  9000     // if swing-up has not reached catch/brake by then, abort
#define WHEEL_MAX_RADS    400.0f   // motor/driver protection. PLACEHOLDER, verify.
#define VBAT_CUTOFF       9.9f     // 3S low-voltage limit
#define VBAT_IMPLAUSIBLE  6.0f     // below this the sense circuit is lying, ignore
#define VBAT_DIVIDER_RATIO 11.0f // ID04: 10 kOhm / 1 kOhm divider
#define VBAT_CONTROL_HEADROOM_DEFAULT 0.0f // tuned swing-up uses full measured pack voltage, still capped by VOLT_LIMIT

/* ====================== SWING-UP ====================================== */
// Experimental energy-pump mode. SWING starts here, then auto-catches into
// LQR near upright. Keep this deliberately gentler than VOLT_LIMIT: from
// hanging down, LQR is not valid yet, so this is a separate controller.
#define SWING_MIN_RATE          0.08f
#define SWING_VOLT_MAX_DEFAULT          12.0f
#define SWING_KICK_VOLT_DEFAULT         12.0f
#define SWING_CATCH_PSI_RAD_DEFAULT     0.26f
#define SWING_CATCH_PSIDOT_MAX_DEFAULT  3.0f

/* ====================== OBJECTS ====================================== */
BLDCMotor motor = BLDCMotor(7);
BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_FOC_IN1, PIN_FOC_IN2, PIN_FOC_IN3, PIN_FOC_EN);
SPIClass vspi(VSPI);
MagneticSensorMT6816 sensor = MagneticSensorMT6816(PIN_ENC_CS);
BluetoothSerial SerialBT;
Preferences prefs;

/* ====================== STATE ======================================== */
bool  foc_ready = false;
bool  armed     = false;
bool  swing_mode = false;
bool  swing_one_shot = false;
bool  catch_brake_mode = false;
float psi       = 0.0f;     // 0 = upright, +-pi = hanging
float psidot    = 0.0f;     // rad/s, sign-corrected
float psi_offset= 0.0f;     // from the hang capture
float psi_trim  = 0.0f;
float gyro_bias = 0.0f;
bool  accel_trusted = true;
float vbat      = 12.0f;
float vbat_min_run = 12.0f;
bool  vbat_initialized = false;
float u_cmd     = 0.0f;
uint32_t lastLoopUs = 0, armedAtMs = 0, catchBrakeStartMs = 0, swingStartMs = 0, catchRetryUntilMs = 0;
bool  batchk_override = false;
bool  dbg_stream = false;

// Runtime copies of the two sign conventions, so SIGN / GYROSIGN can flip
// them mid-session without a reflash. Declared HERE, above imuRead(), because
// imuRead has to use gyro_sign_rt -- if it read the #define instead, the
// GYROSIGN command would print a cheerful confirmation and change nothing.
// Once a sign is settled on the bench, make it permanent in the #define.
float control_sign_rt = CONTROL_SIGN;
float gyro_sign_rt    = GYRO_SIGN;
float swing_sign_rt   = -1.0f;
float swing_volt_max_rt = SWING_VOLT_MAX_DEFAULT;
float swing_kick_volt_rt = SWING_KICK_VOLT_DEFAULT;
float swing_catch_psi_rt = SWING_CATCH_PSI_RAD_DEFAULT;
float swing_catch_psidot_rt = SWING_CATCH_PSIDOT_MAX_DEFAULT;
float vbat_headroom_rt = VBAT_CONTROL_HEADROOM_DEFAULT;
int   swing_law_rt = 1;  // 0 = energy-style cos(psi)*psidot, 1 = bang-bang on psidot
float catch_pre_psi_rt = 0.58f;       // one-shot brake starts inside this angle (~33 deg)
float catch_pre_psidot_min_rt = 3.5f; // skip early/low-energy passes that cannot reach upright
float catch_pre_psidot_max_rt = 8.0f; // skip first pass if too hot to brake/catch cleanly
float catch_pre_wheel_max_rt = 45.0f; // skip first pass if wheel is too wound up for clean handoff
float catch_handoff_wheel_max_rt = 45.0f; // require wheel inside this before handing to LQR
float catch_handoff_u_max_rt = 12.0f; // require raw LQR effort to be inside actual voltage authority
float catch_brake_volt_rt = 10.0f;    // voltage used during short catch brake
float catch_brake_ms_rt = 600.0f;     // brake pulse duration before LQR handoff check
float catch_retry_ms_rt = 220.0f;     // after a failed brake, release briefly and wait for next pass
float catch_brake_sign_rt = 1.0f;     // flip with CBSIGN if brake accelerates the fall
float fall_out_rad_rt = FALL_OUT_RAD;

static const char* OTA_HOSTNAME = "rwp-lqr";

/* ====================== HELPERS ====================================== */
static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
static inline float wrapPi(float a) {
  while (a >  3.14159265f) a -= 6.28318531f;
  while (a < -3.14159265f) a += 6.28318531f;
  return a;
}

/* ====================== IMU ========================================== */
static void imuInit() {
  Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x1B); Wire.write(0x10); Wire.endTransmission(); // gyro +-1000
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(); // accel +-4g
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // DLPF 44Hz
}

// Raw read. ax/ay/az in g, gz in rad/s (sign-corrected, bias-removed).
static void imuRead(float* ax_g, float* ay_g, float* az_g, float* gz_rads) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x3B); Wire.endTransmission(false);
  Wire.requestFrom(IMU_ADDR, 14, true);
  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();                      // temperature, discard
  Wire.read(); Wire.read();                      // gx -- swing plane is X-Y, not used
  Wire.read(); Wire.read();                      // gy -- ditto
  int16_t gz = Wire.read() << 8 | Wire.read();

  *ax_g = (float)ax / ACCEL_LSB;
  *ay_g = (float)ay / ACCEL_LSB;
  *az_g = (float)az / ACCEL_LSB;
  *gz_rads = gyro_sign_rt * ((float)gz / GYRO_LSB) * 0.017453292f - gyro_bias;
}

static void imuUpdate(float dt) {
  float ax, ay, az, rate;
  imuRead(&ax, &ay, &az, &rate);

  // Only fuse the accelerometer when it is actually measuring gravity.
  float amag = sqrtf(ax * ax + ay * ay + az * az);
  accel_trusted = fabsf(amag - 1.0f) < ACC_TRUST_BAND;

  float psi_pred = psi + rate * dt;
  if (accel_trusted) {
    float psi_accel = wrapPi(atan2f(ay, ax) - psi_offset);
    psi = wrapPi(psi_pred + (1.0f - COMP_ALPHA) * wrapPi(psi_accel - psi_pred));
  } else {
    psi = wrapPi(psi_pred);      // gyro only; the accel is lying right now
  }
  psidot = rate;
}

/* ---- hang capture: zero AND gyro bias, in one go -------------------- */
// A free pendulum rests CoM-below-pivot; balance vertical is CoM-above-pivot.
// Exactly pi apart by geometry, so lateral CoM offset cancels for free --
// which is why this is captured from hang rather than by holding it upright
// and hoping your hand is vertical.
const int   CAL_SAMPLES    = 500;
const float CAL_MAX_SPREAD = 0.05f;   // rad/s of gz spread -- above this it is still moving

static bool captureFromHanging() {
  delay(100);
  float gsum = 0, axs = 0, ays = 0, gmin = 1e6f, gmax = -1e6f;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    float ax, ay, az, r;
    // NOTE: read raw here, bias not yet known -- undo the subtraction.
    imuRead(&ax, &ay, &az, &r);
    r += gyro_bias;
    gsum += r; axs += ax; ays += ay;
    if (r < gmin) gmin = r;
    if (r > gmax) gmax = r;
    delay(2);
  }
  float spread = gmax - gmin;
  if (spread > CAL_MAX_SPREAD) {
    SerialBT.printf("REFUSED: still swinging (gz spread %.3f > %.3f). Let it settle.\n",
                    spread, CAL_MAX_SPREAD);
    return false;
  }
  gyro_bias  = gsum / CAL_SAMPLES;
  float raw  = atan2f(ays / CAL_SAMPLES, axs / CAL_SAMPLES);
  psi_offset = wrapPi(raw - PI);
  psi        = PI;                    // we are, by definition, hanging
  SerialBT.printf("ZERO ok: offset %+.2f deg, gyro_bias %+.4f rad/s, spread %.4f\n",
                  psi_offset * 57.2958f, gyro_bias, spread);
  return true;
}

/* ====================== BATTERY ====================================== */
static void readBattery() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_VBAT);
  const float v = (mv / 8.0f) * 0.001f * VBAT_DIVIDER_RATIO;
  if (!vbat_initialized) { vbat = v; vbat_initialized = true; }
  else                    { vbat = 0.9f * vbat + 0.1f * v; }
}
static float availableVoltageLimit() {
  if (vbat < VBAT_IMPLAUSIBLE) return VOLT_LIMIT; // sense circuit unplugged/lying: keep old behavior
  return clampf(vbat - vbat_headroom_rt, 0.0f, VOLT_LIMIT);
}
static void syncVoltageLimitsToBattery() {
  if (!foc_ready) return;
  const float supply = (vbat < VBAT_IMPLAUSIBLE) ? VOLT_LIMIT : vbat;
  const float limit = availableVoltageLimit();
  driver.voltage_power_supply = supply;  // SimpleFOC converts requested volts to duty from this
  driver.voltage_limit = limit;
  motor.voltage_limit = limit;
}
static bool batteryBlocks() {
  if (batchk_override) return false;
  if (vbat < VBAT_IMPLAUSIBLE) return false;   // sense circuit unplugged, don't lock the user out
  return vbat < VBAT_CUTOFF;
}

/* ====================== CONTROL ====================================== */
// u = -K x, x = [psi - trim, psidot, wheel]. Direct voltage, no inner loop:
// the motor is a torque source in voltage mode, and LQR's B matrix already
// assumes torque authority. Adding a velocity PID underneath would put an
// unmodelled lag inside the loop LQR thinks it owns.
static float lqrCommand(float p, float pd, float wheel) {
  return -(K_psi * (p - psi_trim) + K_psidot * pd + K_wheel * wheel);
}

static float swingCommand(float p, float pd) {
  // Pump energy with the sign of angle * angular velocity. Near the dead-hang
  // point psidot can be nearly zero, so add a small kick based on which side of
  // hang it is on. If this damps instead of pumps, send SWINGSIGN and retry.
  float rate = pd;
  if (fabsf(rate) < SWING_MIN_RATE) {
    rate = (sinf(p) >= 0.0f) ? SWING_MIN_RATE : -SWING_MIN_RATE;
  }
  float switchSignal = (swing_law_rt == 1) ? rate : (cosf(p) * rate);
  float pump = swing_sign_rt * swing_kick_volt_rt * (switchSignal >= 0.0f ? 1.0f : -1.0f);
  const float limit = fminf(swing_volt_max_rt, availableVoltageLimit());
  return clampf(pump, -limit, limit);
}

static float catchBrakeCommand(float pd) {
  float s = (pd >= 0.0f) ? 1.0f : -1.0f;
  float limit = fminf(catch_brake_volt_rt, availableVoltageLimit());
  // Brake hard when flying through upright, but back off if the pre-catch
  // speed is already low. Keep a firm minimum so slow/awkward passes do not
  // get a token brake and then miss the handoff entirely.
  float speedScale = clampf(fabsf(pd) / swing_catch_psidot_rt, 0.50f, 1.0f);
  float brake = catch_brake_volt_rt * speedScale;
  return clampf(catch_brake_sign_rt * s * brake, -limit, limit);
}

static void disarm(const char* why) {
  armed = false;
  swing_mode = false;
  swing_one_shot = false;
  catch_brake_mode = false;
  u_cmd = 0.0f;
  if (foc_ready) { motor.move(0.0f); motor.disable(); }
  SerialBT.printf("DISARMED (%s). psi %+.1f deg, wheel %+.0f rad/s\n",
                  why, psi * 57.2958f, motor.shaft_velocity);
  SerialBT.printf("run min vbat %.2f V\n", vbat_min_run);
}

static void doArm() {
  if (!foc_ready) { SerialBT.println("REFUSED: FOC not ready."); return; }
  if (armed)      { SerialBT.println("REFUSED: already armed."); return; }
  readBattery();
  syncVoltageLimitsToBattery();
  if (batteryBlocks()) {
    SerialBT.printf("REFUSED: battery %.2fV below %.2fV. BATCHK to override.\n", vbat, VBAT_CUTOFF);
    return;
  }
  if (fabsf(psi) > ARM_PSI_MAX_RAD) {
    SerialBT.printf("REFUSED: psi %+.1f deg, need within %.1f. Hold it upright.\n",
                    psi * 57.2958f, ARM_PSI_MAX_RAD * 57.2958f);
    return;
  }
  if (fabsf(psidot) > ARM_PSIDOT_MAX) {
    SerialBT.printf("REFUSED: psidot %+.2f rad/s, need within %.2f. Hold it still.\n",
                    psidot, ARM_PSIDOT_MAX);
    return;
  }
  psi_trim = 0.0f;
  u_cmd = 0.0f;
  vbat_min_run = vbat;
  catchRetryUntilMs = 0;
  motor.enable();
  armed = true;
  swing_mode = false;
  armedAtMs = millis();
  SerialBT.println("ARMED -- let go.");
}

static void doSwing(bool oneShot) {
  if (!foc_ready) { SerialBT.println("REFUSED: FOC not ready."); return; }
  if (armed)      { SerialBT.println("REFUSED: already armed."); return; }
  if (swing_mode) { SerialBT.println("REFUSED: already swinging."); return; }
  readBattery();
  syncVoltageLimitsToBattery();
  if (batteryBlocks()) {
    SerialBT.printf("REFUSED: battery %.2fV below %.2fV. BATCHK to override.\n", vbat, VBAT_CUTOFF);
    return;
  }
  psi_trim = 0.0f;
  u_cmd = 0.0f;
  vbat_min_run = vbat;
  motor.enable();
  swing_mode = true;
  swing_one_shot = oneShot;
  catch_brake_mode = false;
  catchRetryUntilMs = 0;
  swingStartMs = millis();
  SerialBT.println(oneShot
                   ? "SWING1 -- smart launch, brake/catch, retry bad brake passes."
                   : "SWING -- pumping toward upright, auto-catch to LQR.");
}

static void doStart() {
  if (!foc_ready) { SerialBT.println("REFUSED: FOC not ready."); return; }
  if (armed)      { SerialBT.println("REFUSED: already armed."); return; }
  if (swing_mode) { SerialBT.println("REFUSED: already swinging."); return; }
  motor.disable();
  u_cmd = 0.0f;
  SerialBT.println("START -- hold hanging still; capturing ZERO...");
  if (!captureFromHanging()) {
    SerialBT.println("START aborted: hang was not still enough.");
    return;
  }
  doSwing(true);
}

/* ====================== BLUETOOTH ==================================== */
static void saveGains() {
  prefs.begin("rwp", false);
  prefs.putFloat("kpsi", K_psi);
  prefs.putFloat("kpsd", K_psidot);
  prefs.putFloat("kwhl", K_wheel);
  prefs.putFloat("trimk", TRIM_K);
  prefs.putFloat("sk", swing_kick_volt_rt);
  prefs.putFloat("sv", swing_volt_max_rt);
  prefs.putFloat("sc", swing_catch_psi_rt);
  prefs.putFloat("sd", swing_catch_psidot_rt);
  prefs.putFloat("vh", vbat_headroom_rt);
  prefs.putInt("sm", swing_law_rt);
  prefs.putFloat("cp", catch_pre_psi_rt);
  prefs.putFloat("cn", catch_pre_psidot_min_rt);
  prefs.putFloat("cx", catch_pre_psidot_max_rt);
  prefs.putFloat("cw", catch_pre_wheel_max_rt);
  prefs.putFloat("hw", catch_handoff_wheel_max_rt);
  prefs.putFloat("hu", catch_handoff_u_max_rt);
  prefs.putFloat("cb", catch_brake_volt_rt);
  prefs.putFloat("ct", catch_brake_ms_rt);
  prefs.putFloat("cr", catch_retry_ms_rt);
  prefs.putFloat("cbs", catch_brake_sign_rt);
  prefs.putFloat("fl", fall_out_rad_rt);
  prefs.end();
  SerialBT.println("saved gains + swing profile.");
}
static void loadGains() {
  prefs.begin("rwp", true);
  K_psi    = prefs.getFloat("kpsi", K_psi);
  K_psidot = prefs.getFloat("kpsd", K_psidot);
  K_wheel  = prefs.getFloat("kwhl", K_wheel);
  TRIM_K   = prefs.getFloat("trimk", TRIM_K);
  swing_kick_volt_rt = prefs.getFloat("sk", swing_kick_volt_rt);
  swing_volt_max_rt = prefs.getFloat("sv", swing_volt_max_rt);
  swing_catch_psi_rt = prefs.getFloat("sc", swing_catch_psi_rt);
  swing_catch_psidot_rt = prefs.getFloat("sd", swing_catch_psidot_rt);
  vbat_headroom_rt = prefs.getFloat("vh", vbat_headroom_rt);
  swing_law_rt = prefs.getInt("sm", swing_law_rt);
  catch_pre_psi_rt = prefs.getFloat("cp", catch_pre_psi_rt);
  catch_pre_psidot_min_rt = prefs.getFloat("cn", catch_pre_psidot_min_rt);
  catch_pre_psidot_max_rt = prefs.getFloat("cx", catch_pre_psidot_max_rt);
  catch_pre_wheel_max_rt = prefs.getFloat("cw", catch_pre_wheel_max_rt);
  catch_handoff_wheel_max_rt = prefs.getFloat("hw", catch_handoff_wheel_max_rt);
  catch_handoff_u_max_rt = prefs.getFloat("hu", catch_handoff_u_max_rt);
  catch_brake_volt_rt = prefs.getFloat("cb", catch_brake_volt_rt);
  catch_brake_ms_rt = prefs.getFloat("ct", catch_brake_ms_rt);
  catch_retry_ms_rt = prefs.getFloat("cr", catch_retry_ms_rt);
  catch_brake_sign_rt = prefs.getFloat("cbs", catch_brake_sign_rt);
  fall_out_rad_rt = prefs.getFloat("fl", fall_out_rad_rt);
  prefs.end();
}

static void help() {
  SerialBT.println(
    "START            auto-ZERO while hanging still, then swing/catch LQR\n"
    "ARM / OFF        arm LQR near upright / disarm\n"
    "SWING            swing up from hanging, then auto-catch into LQR\n"
    "SWING1           smart swing: launch, brake/catch, retry bad brake passes\n"
    "ZERO             recapture hang zero + gyro bias (must be hanging still)\n"
    "T                one-shot telemetry\n"
    "DBG              toggle continuous telemetry stream\n"
    "DBGON / DBGOFF   force continuous telemetry on / off\n"
    "G                show gains\n"
    "LP<v> LD<v> LW<v>  set K_psi / K_psidot / K_wheel  (bare LP = nudge up, LP- = down)\n"
    "LSTEP<v>         nudge size\n"
    "TRIM / TRIM0     toggle trim integrator / zero it\n"
    "TRIMK<v>         trim gain\n"
    "SAVE             persist gains + swing profile to flash\n"
    "BATCHK           override the low-battery lockout\n"
    "SIGN             flip CONTROL_SIGN at runtime (diagnostic)\n"
    "GYROSIGN         flip the gyro sign at runtime (diagnostic)\n"
    "SWINGSIGN        flip swing-up pump sign (diagnostic)\n"
    "SK<v> SV<v>      swing kick / max voltage\n"
    "SC<v> SD<v>      swing catch psi rad / psidot rad/s\n"
    "SM0 / SM1        swing law: energy-style / rate bang-bang\n"
    "CP<v> CN<v> CX<v> one-shot pre-catch rad / min arm rate / max arm rate\n"
    "CW<v>             max wheel rate allowed before starting brake\n"
    "HW<v> HU<v>       max wheel rate / raw LQR volts allowed at handoff\n"
    "CB<v> CT<v> CR<v> one-shot brake V / max brake ms / retry cooldown ms\n"
    "CBSIGN           flip one-shot catch-brake sign\n"
    "FL<v>            fall-out disarm angle in radians\n"
    "VH<v>            battery voltage headroom before clamp (VH0 = full send)");
}

static void initOTA() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 8000) {
    delay(100);
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi OTA not connected; USB/Bluetooth control still available.");
    SerialBT.println("WiFi OTA not connected.");
    return;
  }

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA
    .onStart([]() {
      armed = false;
      swing_mode = false;
      u_cmd = 0.0f;
      if (foc_ready) {
        motor.move(0.0f);
        motor.disable();
      }
      SerialBT.println("OTA start -- motor disabled.");
    })
    .onEnd([]() {
      SerialBT.println("OTA end.");
    })
    .onError([](ota_error_t error) {
      SerialBT.printf("OTA error %u\n", error);
    });
  ArduinoOTA.begin();

  Serial.printf("WiFi OTA ready: %s at %s\n", OTA_HOSTNAME, WiFi.localIP().toString().c_str());
  SerialBT.printf("WiFi OTA ready: %s at %s\n", OTA_HOSTNAME, WiFi.localIP().toString().c_str());
}

static void pollBluetooth() {
  static String cmd;
  while (SerialBT.available()) {
    char c = SerialBT.read();
    if (c == '\n' || c == '\r') {
      cmd.trim(); cmd.toUpperCase();
      if (cmd.length()) {
        if      (cmd == "?" || cmd == "HELP") help();
        else if (cmd == "OFF")    disarm("user");
        else if (cmd == "ARM")    doArm();
        else if (cmd == "START")  doStart();
        else if (cmd == "SWING")  doSwing(false);
        else if (cmd == "SWING1") doSwing(true);
        else if (cmd == "ZERO") {
          if (armed || swing_mode) SerialBT.println("REFUSED: disarm first.");
          else captureFromHanging();
        }
        else if (cmd == "T") {
          SerialBT.printf("psi %+7.2f deg  psidot %+7.3f  wheel %+8.1f  u %+6.2f V  "
                          "vbat %.2f  trim %+.2f deg  armed %d  accel %s\n",
                          psi * 57.2958f, psidot, motor.shaft_velocity, u_cmd,
                          vbat, psi_trim * 57.2958f, armed,
                          swing_mode ? "swing" : (accel_trusted ? "ok" : "BLIND"));
        }
        else if (cmd == "DBG")    { dbg_stream = !dbg_stream;
                                    SerialBT.printf("dbg %s\n", dbg_stream ? "on" : "off"); }
        else if (cmd == "DBGON")  { dbg_stream = true; SerialBT.println("dbg on"); }
        else if (cmd == "DBGOFF") { dbg_stream = false; SerialBT.println("dbg off"); }
        else if (cmd == "G") {
          SerialBT.printf("K_psi %.4f  K_psidot %.4f  K_wheel %.4f  (ratio %.1f)\n"
                          "lqrStep %.3f  TRIM_K %.2e  trim %s\n"
                          "CONTROL_SIGN %+.0f  GYRO_SIGN %+.0f\n"
                          "SWING_SIGN %+.0f  SM %d  SK %.2f  SV %.2f  SC %.3f  SD %.2f\n",
                          K_psi, K_psidot, K_wheel,
                          K_psidot != 0 ? K_psi / K_psidot : 0.0f,
                          lqrStep, TRIM_K, trim_enabled ? "on" : "off",
                          control_sign_rt, gyro_sign_rt,
                          swing_sign_rt, swing_law_rt, swing_kick_volt_rt, swing_volt_max_rt,
                          swing_catch_psi_rt, swing_catch_psidot_rt);
          SerialBT.printf("vbat %.2f  vlimit %.2f  headroom %.2f\n",
                          vbat, availableVoltageLimit(), vbat_headroom_rt);
          SerialBT.printf("one-shot CP %.3f  CN %.2f  CX %.2f  CW %.0f  HW %.0f  HU %.1f  CB %.2f  CT %.0f ms  CR %.0f ms  CBSIGN %+.0f\n",
                          catch_pre_psi_rt, catch_pre_psidot_min_rt,
                          catch_pre_psidot_max_rt, catch_pre_wheel_max_rt,
                          catch_handoff_wheel_max_rt, catch_handoff_u_max_rt, catch_brake_volt_rt,
                          catch_brake_ms_rt, catch_retry_ms_rt, catch_brake_sign_rt);
          SerialBT.printf("fallLimit %.3f rad (%.1f deg)\n",
                          fall_out_rad_rt, fall_out_rad_rt * 57.2958f);
        }
        else if (cmd == "SAVE")   saveGains();
        else if (cmd == "BATCHK") { batchk_override = !batchk_override;
                                    SerialBT.printf("batt override %s\n", batchk_override ? "ON" : "off"); }
        else if (cmd == "SIGN")   { control_sign_rt = -control_sign_rt;
                                    SerialBT.printf("CONTROL_SIGN %+.0f\n", control_sign_rt); }
        else if (cmd == "GYROSIGN"){ gyro_sign_rt = -gyro_sign_rt;
                                    SerialBT.printf("GYRO_SIGN %+.0f -- recheck psidot direction\n", gyro_sign_rt); }
        else if (cmd == "SWINGSIGN"){ swing_sign_rt = -swing_sign_rt;
                                    SerialBT.printf("SWING_SIGN %+.0f\n", swing_sign_rt); }
        else if (cmd.startsWith("SK")) { swing_kick_volt_rt = clampf(cmd.substring(2).toFloat(), 0.0f, VOLT_LIMIT);
                                    SerialBT.printf("SK %.2f\n", swing_kick_volt_rt); }
        else if (cmd.startsWith("SV")) { swing_volt_max_rt = clampf(cmd.substring(2).toFloat(), 0.0f, VOLT_LIMIT);
                                    SerialBT.printf("SV %.2f\n", swing_volt_max_rt); }
        else if (cmd.startsWith("SC")) { swing_catch_psi_rt = clampf(cmd.substring(2).toFloat(), 0.05f, 1.20f);
                                    SerialBT.printf("SC %.3f rad (%.1f deg)\n", swing_catch_psi_rt, swing_catch_psi_rt * 57.2958f); }
        else if (cmd.startsWith("SD")) { swing_catch_psidot_rt = clampf(cmd.substring(2).toFloat(), 0.5f, 30.0f);
                                    SerialBT.printf("SD %.2f\n", swing_catch_psidot_rt); }
        else if (cmd.startsWith("SM")) { swing_law_rt = (cmd.substring(2).toInt() == 1) ? 1 : 0;
                                    SerialBT.printf("SM %d (%s)\n", swing_law_rt,
                                                    swing_law_rt == 1 ? "rate bang-bang" : "energy"); }
        else if (cmd.startsWith("CP")) { catch_pre_psi_rt = clampf(cmd.substring(2).toFloat(), 0.10f, 1.20f);
                                    SerialBT.printf("CP %.3f rad (%.1f deg)\n", catch_pre_psi_rt, catch_pre_psi_rt * 57.2958f); }
        else if (cmd.startsWith("CN")) { catch_pre_psidot_min_rt = clampf(cmd.substring(2).toFloat(), 0.0f, 15.0f);
                                    SerialBT.printf("CN %.2f rad/s\n", catch_pre_psidot_min_rt); }
        else if (cmd.startsWith("CX")) { catch_pre_psidot_max_rt = clampf(cmd.substring(2).toFloat(), 1.0f, 20.0f);
                                    SerialBT.printf("CX %.2f rad/s\n", catch_pre_psidot_max_rt); }
        else if (cmd.startsWith("CW")) { catch_pre_wheel_max_rt = clampf(cmd.substring(2).toFloat(), 0.0f, 150.0f);
                                    SerialBT.printf("CW %.0f rad/s\n", catch_pre_wheel_max_rt); }
        else if (cmd.startsWith("HW")) { catch_handoff_wheel_max_rt = clampf(cmd.substring(2).toFloat(), 0.0f, 150.0f);
                                    SerialBT.printf("HW %.0f rad/s\n", catch_handoff_wheel_max_rt); }
        else if (cmd.startsWith("HU")) { catch_handoff_u_max_rt = clampf(cmd.substring(2).toFloat(), 0.0f, VOLT_LIMIT);
                                    SerialBT.printf("HU %.1f V\n", catch_handoff_u_max_rt); }
        else if (cmd == "CBSIGN") { catch_brake_sign_rt = -catch_brake_sign_rt;
                                    SerialBT.printf("CBSIGN %+.0f\n", catch_brake_sign_rt); }
        else if (cmd.startsWith("FL")) { fall_out_rad_rt = clampf(cmd.substring(2).toFloat(), 0.25f, 0.90f);
                                    SerialBT.printf("FL %.3f rad (%.1f deg)\n", fall_out_rad_rt, fall_out_rad_rt * 57.2958f); }
        else if (cmd.startsWith("CB")) { catch_brake_volt_rt = clampf(cmd.substring(2).toFloat(), 0.0f, VOLT_LIMIT);
                                    SerialBT.printf("CB %.2f\n", catch_brake_volt_rt); }
        else if (cmd.startsWith("CT")) { catch_brake_ms_rt = clampf(cmd.substring(2).toFloat(), 0.0f, 600.0f);
                                    SerialBT.printf("CT %.0f ms\n", catch_brake_ms_rt); }
        else if (cmd.startsWith("CR")) { catch_retry_ms_rt = clampf(cmd.substring(2).toFloat(), 0.0f, 1000.0f);
                                    SerialBT.printf("CR %.0f ms\n", catch_retry_ms_rt); }
        else if (cmd.startsWith("VH")) { vbat_headroom_rt = clampf(cmd.substring(2).toFloat(), 0.0f, 2.0f);
                                    syncVoltageLimitsToBattery();
                                    SerialBT.printf("VH %.2f  vlimit %.2f\n", vbat_headroom_rt, availableVoltageLimit()); }
        else if (cmd == "TRIM")   { trim_enabled = !trim_enabled;
                                    SerialBT.printf("trim %s\n", trim_enabled ? "on" : "off"); }
        else if (cmd == "TRIM0")  { psi_trim = 0.0f; SerialBT.println("trim zeroed."); }
        else if (cmd.startsWith("TRIMK")) { TRIM_K = cmd.substring(5).toFloat();
                                    SerialBT.printf("TRIM_K %.2e\n", TRIM_K); }
        else if (cmd.startsWith("LSTEP")) { lqrStep = cmd.substring(5).toFloat();
                                    SerialBT.printf("lqrStep %.3f\n", lqrStep); }
        else if (cmd == "LP" || cmd == "LP-") { K_psi += (cmd == "LP-") ? -lqrStep : lqrStep;
                                    SerialBT.printf("K_psi %.4f\n", K_psi); }
        else if (cmd.startsWith("LP")) { K_psi = cmd.substring(2).toFloat();
                                    SerialBT.printf("K_psi %.4f\n", K_psi); }
        else if (cmd == "LD" || cmd == "LD-") { K_psidot += (cmd == "LD-") ? -lqrStep : lqrStep;
                                    SerialBT.printf("K_psidot %.4f\n", K_psidot); }
        else if (cmd.startsWith("LD")) { K_psidot = cmd.substring(2).toFloat();
                                    SerialBT.printf("K_psidot %.4f\n", K_psidot); }
        else if (cmd == "LW" || cmd == "LW-") { K_wheel += (cmd == "LW-") ? -lqrStep : lqrStep;
                                    SerialBT.printf("K_wheel %.4f\n", K_wheel); }
        else if (cmd.startsWith("LW")) { K_wheel = cmd.substring(2).toFloat();
                                    SerialBT.printf("K_wheel %.4f\n", K_wheel); }
        else SerialBT.println("? -- send HELP");
      }
      cmd = "";
    } else if (cmd.length() < 32) {
      cmd += c;
    }
  }
}

/* ====================== SETUP ======================================== */
void setup() {
  Serial.begin(115200);
  SerialBT.begin("RWP");
  loadGains();

  imuInit();
  analogReadResolution(12);
#if defined(ADC_11db)
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
#elif defined(ADC_ATTEN_DB_11)
  analogSetPinAttenuation(PIN_VBAT, ADC_ATTEN_DB_11);
#endif

  vspi.begin(PIN_ENC_CLK, PIN_ENC_MISO, PIN_ENC_MOSI, PIN_ENC_CS);
  sensor.init(&vspi);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = VOLT_LIMIT;
  driver.voltage_limit = VOLT_LIMIT;
  driver.init();
  motor.linkDriver(&driver);

  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = VOLT_LIMIT;
  motor.LPF_velocity.Tf = 0.01f;
  // motor.phase_resistance deliberately NOT set: setting it makes
  // motor.move() take AMPS instead of VOLTS and drags current_limit into
  // the path. None of the working sketches set it.

#if FOC_AUTOCAL
  Serial.println("FOC_AUTOCAL on -- aligning, keep the wheel free to turn...");
#else
  motor.sensor_direction    = FOC_SENSOR_DIRECTION;
  motor.zero_electric_angle = FOC_ZERO_ELECTRIC_ANGLE;
#endif

  motor.useMonitoring(Serial);
  motor.init();
  foc_ready = motor.initFOC();

  Serial.printf("\n=== FOC ===\n  ok %d\n  sensor_direction %d\n"
                 "  zero_electric_angle %.6f\n  (hardcoded %.6f, delta %.6f)\n===\n\n",
                 (int)foc_ready, (int)motor.sensor_direction,
                 motor.zero_electric_angle, (double)FOC_ZERO_ELECTRIC_ANGLE,
                 motor.zero_electric_angle - (double)FOC_ZERO_ELECTRIC_ANGLE);

  motor.disable();               // start dead. arming is a deliberate act.

  readBattery();
  syncVoltageLimitsToBattery();
  SerialBT.printf("RWP LQR v16 ready. FOC %s. vbat %.2f V\n",
                  foc_ready ? "ok" : "FAILED", vbat);
  SerialBT.println("Let it hang still, send START to auto-zero, swing up, and balance.");
  SerialBT.println("Send HELP for commands.");
  initOTA();

  lastLoopUs = micros();
}

/* ====================== LOOP ========================================= */
void loop() {
  ArduinoOTA.handle();
  motor.loopFOC();

  uint32_t now = micros();
  if ((uint32_t)(now - lastLoopUs) >= LOOP_PERIOD_US) {
    float dt = (now - lastLoopUs) * 1e-6f;
    if (dt <= 0.0f || dt > 0.05f) dt = LOOP_PERIOD_US * 1e-6f;
    lastLoopUs = now;

    imuUpdate(dt);
    readBattery();
    syncVoltageLimitsToBattery();
    if ((armed || swing_mode) && vbat < vbat_min_run) {
      vbat_min_run = vbat;
    }

    float wheel = motor.shaft_velocity;

    if (armed) {
      // --- safety, checked before anything is commanded ---
      float fallLimit = fall_out_rad_rt;
      if (millis() - armedAtMs < CATCH_RECOVERY_MS) {
        fallLimit = max(fall_out_rad_rt, swing_catch_psi_rt + 0.35f);
      }
      if (fabsf(psi) > fallLimit)        { disarm("fell out"); }
      else if (fabsf(wheel) > WHEEL_MAX_RADS) { disarm("wheel overspeed"); }
      else if (batteryBlocks())             { disarm("battery low"); }
      else {
        float u = lqrCommand(psi, psidot, wheel);

        // Integral trim: a wheel that keeps accelerating one way means the
        // commanded upright is not the real balance point. Walk it slowly.
        if (trim_enabled) {
          psi_trim = clampf(psi_trim + TRIM_K * wheel * dt, -TRIM_MAX, TRIM_MAX);
        }

        u = control_sign_rt * u;
        u_cmd = clampf(u, -motor.voltage_limit, motor.voltage_limit);
      }
    } else if (swing_mode) {
      if (fabsf(wheel) > WHEEL_MAX_RADS) { disarm("wheel overspeed"); }
      else if (batteryBlocks())          { disarm("battery low"); }
      else if (!catch_brake_mode && millis() - swingStartMs > SWING_TIMEOUT_MS) {
        disarm("swing timeout");
      }
      else if (catch_brake_mode) {
        float rawLqr = lqrCommand(psi, psidot, wheel);
        if (fabsf(psi) < swing_catch_psi_rt &&
            fabsf(psidot) < swing_catch_psidot_rt &&
            fabsf(wheel) < catch_handoff_wheel_max_rt &&
            fabsf(rawLqr) < catch_handoff_u_max_rt) {
          psi_trim = 0.0f;
          u_cmd = 0.0f;
          armed = true;
          swing_mode = false;
          swing_one_shot = false;
          catch_brake_mode = false;
          armedAtMs = millis();
          SerialBT.printf("ONE-SHOT CATCH -- LQR armed. psi %+.1f deg, psidot %+.2f, wheel %+.0f rad/s, raw_u %+.2f, sign %+.0f, min_vbat %.2f\n",
                          psi * 57.2958f, psidot, wheel, rawLqr, control_sign_rt, vbat_min_run);
        } else if (millis() - catchBrakeStartMs < (uint32_t)catch_brake_ms_rt) {
          u_cmd = catchBrakeCommand(psidot);
        } else {
          catch_brake_mode = false;
          catchRetryUntilMs = millis() + (uint32_t)catch_retry_ms_rt;
          u_cmd = 0.0f;
          SerialBT.printf("ONE-SHOT RETRY. psi %+.1f deg, psidot %+.2f, wheel %+.0f rad/s, raw_u %+.2f -- not catchable after %.0f ms\n",
                          psi * 57.2958f, psidot, wheel, rawLqr, catch_brake_ms_rt);
        }
      }
      else if (swing_one_shot &&
               millis() >= catchRetryUntilMs &&
               fabsf(psi) < catch_pre_psi_rt &&
               (fabsf(psidot) < 1.0f || psi * psidot < 0.0f)) {
        if (fabsf(psidot) > catch_pre_psidot_max_rt) {
          u_cmd = 0.0f;
          SerialBT.printf("ONE-SHOT SKIP HOT. psi %+.1f deg, psidot %+.2f > %.2f, wheel %+.0f rad/s\n",
                          psi * 57.2958f, psidot, catch_pre_psidot_max_rt, wheel);
        } else if (fabsf(psi) > swing_catch_psi_rt &&
                   fabsf(psidot) < catch_pre_psidot_min_rt) {
          u_cmd = 0.0f;
          SerialBT.printf("ONE-SHOT SKIP COLD. psi %+.1f deg, psidot %+.2f < %.2f, wheel %+.0f rad/s\n",
                          psi * 57.2958f, psidot, catch_pre_psidot_min_rt, wheel);
        } else if (fabsf(wheel) > catch_pre_wheel_max_rt) {
          u_cmd = 0.0f;
          SerialBT.printf("ONE-SHOT SKIP WHEEL. psi %+.1f deg, psidot %+.2f, wheel %+.0f > %.0f rad/s\n",
                          psi * 57.2958f, psidot, wheel, catch_pre_wheel_max_rt);
        } else {
          catch_brake_mode = true;
          catchBrakeStartMs = millis();
          u_cmd = catchBrakeCommand(psidot);
          SerialBT.printf("ONE-SHOT BRAKE. psi %+.1f deg, psidot %+.2f, wheel %+.0f rad/s, u %+.2f\n",
                          psi * 57.2958f, psidot, wheel, u_cmd);
        }
      }
      else if (fabsf(psi) < swing_catch_psi_rt &&
               fabsf(psidot) < swing_catch_psidot_rt &&
               (fabsf(psidot) < 1.0f || psi * psidot < 0.0f)) {
        float rawLqr = lqrCommand(psi, psidot, wheel);
        if (fabsf(wheel) < catch_handoff_wheel_max_rt &&
            fabsf(rawLqr) < catch_handoff_u_max_rt) {
          psi_trim = 0.0f;
          u_cmd = 0.0f;
          armed = true;
          swing_mode = false;
          armedAtMs = millis();
          SerialBT.printf("AUTO-CATCH -- LQR armed. psi %+.1f deg, psidot %+.2f, wheel %+.0f rad/s, raw_u %+.2f, sign %+.0f, min_vbat %.2f\n",
                          psi * 57.2958f, psidot, wheel, rawLqr, control_sign_rt, vbat_min_run);
        } else {
          u_cmd = 0.0f;
          SerialBT.printf("AUTO-CATCH SKIP. psi %+.1f deg, psidot %+.2f, wheel %+.0f rad/s, raw_u %+.2f\n",
                          psi * 57.2958f, psidot, wheel, rawLqr);
        }
      } else {
        u_cmd = swingCommand(psi, psidot);
      }
    } else {
      u_cmd = 0.0f;
    }

    motor.move((armed || swing_mode) ? u_cmd : 0.0f);

    if (dbg_stream) {
      static uint32_t lastDbg = 0;
      if (millis() - lastDbg > 100) {
        lastDbg = millis();
        SerialBT.printf("%+7.2f %+7.3f %+8.1f %+6.2f %s\n",
                        psi * 57.2958f, psidot, wheel, u_cmd,
                        catch_brake_mode ? "BRAKE" : (accel_trusted ? "" : "BLIND"));
      }
    }
  }

  pollBluetooth();
}

/* =====================================================================
 * BRINGUP ORDER -- do not skip ahead
 *
 * 0. FIX THE ACTUATOR FIRST. If torque still dies after a few seconds,
 *    stop here. Everything below assumes the motor keeps working.
 *
 * 1. PSIDOT SIGN. Power on, hang still, send ZERO, then DBG. Tip the arm
 *    by hand toward 3 o'clock: psi should rise and psidot should be
 *    POSITIVE simultaneously. If not, send GYROSIGN and re-check, then
 *    make it permanent in GYRO_SIGN.
 *
 * 2. CONTROL SIGN. Hold the arm a few degrees off upright, ARM, and feel
 *    which way the wheel drives. It should try to push the arm back toward
 *    vertical. If it drives it over, send SIGN, disarm, re-arm.
 *
 * 3. GAINS. Start with K_wheel = 0 (LW0) -- get it fighting to stay up at
 *    all before asking it to also stop the wheel running away. Then bring
 *    K_wheel back in. Keep K_psi/K_psidot near 7.2 while scaling.
 *
 * 4. TRIM. Once it holds for a few seconds, enable trim and watch whether
 *    psi_trim converges to a small nonzero value. That value is your real
 *    mechanical offset from the commanded zero.
 *
 * NOTE ON J1: v9's header derives its gains from J1 = 4.946e-3 (T = 1.20 s)
 * while its own code carries J1_PEND = 1.458e-3 (T = 0.65 s), and v7 says
 * 1.72e-3. They cannot all be right. Time a free swing -- release from ~30
 * deg, count 10 periods with a stopwatch, T = total/10, J1 = MGL/(2pi/T)^2.
 * The gains above assume 4.946e-3; if the true value is 1.458e-3 they are
 * roughly 3.4x too soft.
 * ===================================================================== */
