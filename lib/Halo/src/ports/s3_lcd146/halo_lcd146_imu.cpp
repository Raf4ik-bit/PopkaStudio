// The QMI8658 motion sensor of the ESP32-S3-Touch-LCD-1.46 (I2C 0x6B, on the touch's bus): accelerometer +
// gyroscope data for a screen that asks (halo_imu_*) and the chip's own pedometer (halo_steps_*). Copied from the
// round 1.75's port (s3_amoled175/halo_power.cpp) without its interrupt: here the sensor's INT1/INT2 go to the
// TCA9554 expander, not to a GPIO, so motion does not wake the board (Raise stays off) and the steps are read by polling.
#include <sdkconfig.h>
#if defined(HALO_BOARD_LCD146)
#include "halo_lcd146.h"

#define HALO_IMU_WOM_PIN 0x80  // CAL1_H[7:6]: INT1, starting high
#define HALO_IMU_INT_OUT 0x00  // CTRL1: no INT output (nothing reads it)
#define HALO_IMU_INT_NAME "INT1"

static HaloI2c imu;
static bool imu_on, imu_steps;
static uint32_t steps_total, steps_chip, steps_read_ms;
static bool imu_live;  // halo_imu_begin: accel + gyro data instead of wake-on-motion (INT1 off, its interrupt too)
static int imu_mg;     // the wake-on-motion threshold halo_motion_begin set: halo_imu_end goes back to it
static int64_t imu_live_us;

static uint8_t imu_reg(uint8_t r) {
  uint8_t v = 0;
  halo_i2c_read(imu, r, &v, 1);
  return v;
}

static bool imu_wait(uint8_t r, uint8_t mask, uint8_t want, int tries = 100, int step_ms = 5) {
  for (int i = 0; i < tries; i++) {
    if ((imu_reg(r) & mask) == want) return true;
    delay(step_ms);
  }
  return false;
}

// A CTRL9 command with its settings in CAL1..CAL4 (0x08 — wake-on-motion, 0x0D — pedometer, 0x0E — motion): done —
// bit 7 of STATUSINT, then acknowledge. INT1 is off meanwhile (CTRL1), so the handshake does not flip it
static bool imu_cmd(uint8_t cmd, int tries, int step_ms) {
  halo_i2c_write(imu, 0x0A, cmd);
  const bool done = imu_wait(0x2D, 0x80, 0x80, tries, step_ms);
  halo_i2c_write(imu, 0x0A, 0x00);
  imu_wait(0x2D, 0x80, 0x00, tries, step_ms);
  return done;
}
static bool imu_wom_cmd(int tries, int step_ms) {
  return imu_cmd(0x08, tries, step_ms);
}
static bool imu_cal(const uint8_t (&cal)[8], uint8_t cmd, int tries, int step_ms) {  // CAL1_L … CAL4_H, then cmd
  for (int i = 0; i < 8; i++) halo_i2c_write(imu, 0x0B + i, cal[i]);
  return imu_cmd(cmd, tries, step_ms);
}

// Wake-on-motion: after a reset (halo_motion_begin) or from the accel + gyro data (halo_imu_end)
static bool imu_wom(int mg, int tries, int step_ms) {
  halo_i2c_write(imu, 0x02, 0x40);         // CTRL1: address auto-increment, INT pins off
  halo_i2c_write(imu, 0x08, 0x00);         // CTRL7: sensors off
  halo_i2c_write(imu, 0x06, 0x00);         // CTRL5: no filters (as after a reset)
  halo_i2c_write(imu, 0x03, 0x2C);         // CTRL2: ±8 g, low-power 128 Hz
  halo_i2c_write(imu, 0x0B, (uint8_t)mg);  // CAL1_L: threshold, 1 mg per step
  halo_i2c_write(imu, 0x0C, HALO_IMU_WOM_PIN | 0x20);  // CAL1_H: INT1 (INT2 on the 1.75) starting high, skip 32 samples
  const bool done = imu_wom_cmd(tries, step_ms);
  halo_i2c_write(imu, 0x08, 0x01);         // CTRL7: accelerometer on
  halo_i2c_write(imu, 0x02, 0x40 | HALO_IMU_INT_OUT);  // CTRL1: INT1 (INT2 on the 1.75) output on
  return done;
}

// Steps: out of wake-on-motion (threshold 0), then — the sensors off — the pedometer (the datasheet's example for
// 50 Hz with its windows at 62.5 Hz: a 1 s window, 200 mg peak to peak, 100 mg peak, a step 0.4…4 s, 10 steps in a
// row to start counting — those 10 are counted too; the count is updated every step); the accelerometer on, then the
// pedometer, its interrupt to INT2 (not wired), INT1 off. The chip's count starts from 0 again: what it had is in
// steps_total already
static bool imu_activity(int, int tries, int step_ms) {
  halo_i2c_write(imu, 0x02, 0x40);  // CTRL1: address auto-increment, INT pins off
  halo_i2c_write(imu, 0x08, 0x00);  // CTRL7: sensors off
  halo_i2c_write(imu, 0x09, 0x80);  // CTRL8: CTRL9 handshake by STATUSINT.bit7, no engines yet
  halo_i2c_write(imu, 0x0B, 0x00);  // CAL1_L = 0: out of wake-on-motion
  bool done = imu_wom_cmd(tries, step_ms);
  halo_i2c_write(imu, 0x06, 0x00);  // CTRL5: no filters
  halo_i2c_write(imu, 0x03, 0x27);  // CTRL2: ±8 g, 62.5 Hz
  const uint8_t ped1[8] = {62, 0, 0xCC, 0x00, 0x66, 0x00, 0x02, 0x01};  // window, peak to peak, peak; 1st set
  const uint8_t ped2[8] = {250, 0, 25, 10, 0, 1, 0x02, 0x02};             // longest, shortest, entry, -, every; 2nd
  done &= imu_cal(ped1, 0x0D, tries, step_ms) && imu_cal(ped2, 0x0D, tries, step_ms);
  halo_i2c_write(imu, 0x08, 0x01);         // CTRL7: accelerometer on
  halo_i2c_write(imu, 0x09, 0x80 | 0x10);  // CTRL8: the pedometer, its interrupt to INT2 (not wired)
  steps_chip = 0, steps_read_ms = millis();
  return done;
}

// The motion sensor at rest (no data asked for): wake-on-motion, or with steps — the pedometer and Any-Motion (by a
// pointer halo_steps_begin sets: a firmware that never counts steps has none of this code)
static bool (*imu_steps_setup)(int mg, int tries, int step_ms);
static bool imu_rest(int tries, int step_ms) {
  return imu_steps_setup ? imu_steps_setup(imu_mg, tries, step_ms) : imu_wom(imu_mg, tries, step_ms);
}

static void steps_poll() {  // the chip's count into steps_total (it starts from 0 when set up again)
  uint8_t b[3];
  if (!halo_i2c_read(imu, 0x5A, b, 3)) return;
  const uint32_t c = b[0] | b[1] << 8 | (uint32_t)b[2] << 16;
  steps_total += c >= steps_chip ? c - steps_chip : c;
  steps_chip = c, steps_read_ms = millis();
}

bool halo_steps_begin() {
  if (imu_steps) return true;
  if (!imu_mg) return LOG("steps: halo_motion_begin first\n"), false;
  imu_steps = true, imu_steps_setup = imu_activity;
  if (imu_live) return true;  // halo_imu_end comes back to them
  const bool done = imu_activity(imu_mg, 100, 5);
  LOG("steps: the chip's pedometer (62.5 Hz; motion does not wake the board now)%s\n", done ? "" : ", settings NOT confirmed");
  halo_command("imureg", [](const char *a) {  // (debug) imureg R — read, imureg R V — write; hex
    unsigned r = 0, v = 0;
    const int n = sscanf(a, "%x %x", &r, &v);
    if (n == 2) halo_i2c_write(imu, (uint8_t)r, (uint8_t)v);
    if (n >= 1) LOG("imureg 0x%02x = 0x%02x\n", r, imu_reg((uint8_t)r));
  });
  halo_command("steps", [](const char *) {
    LOG("steps: %lu (the chip's count %lu)\n", (unsigned long)halo_steps(),
        (unsigned long)steps_chip);
  });
  return done;
}

uint32_t halo_steps() {
  if (imu_steps && imu && !imu_live && millis() - steps_read_ms >= 500) steps_poll();
  return steps_total;
}

bool halo_motion_begin(int mg) {
  if (imu_live) halo_imu_end();
  if (!imu) imu = halo_i2c(0x6B);
  const uint8_t who = imu ? imu_reg(0x00) : 0;
  if (who != 0x05) return LOG("motion: QMI8658 not found (who am i 0x%02x)\n", who), false;
  halo_i2c_write(imu, 0x60, 0xB0);  // reset; done when 0x4D reads 0x80
  if (!imu_wait(0x4D, 0xFF, 0x80)) return LOG("motion: QMI8658 reset failed\n"), false;
  imu_mg = constrain(mg, 1, 255);
  const bool done = imu_rest(100, 5);
  imu_on = true;
  LOG("motion: wake-on-motion %d mg (QMI8658 " HALO_IMU_INT_NAME ", its INT on the expander: not read)%s\n", mg, done ? "" : ", settings NOT confirmed");
  return done;
}

uint32_t halo_motion_count() {
  return 0;  // (INT1 goes to the expander, not to a GPIO: no edges are counted)
}

// ---------- Motion data: accelerometer + gyroscope for a screen that needs them ----------
// Out of wake-on-motion (datasheet 12.6): sensors off, threshold 0 and the same CTRL9 command; then the configuration
// AmoledImu used on this board (±8 g; ±512 °/s, gyro low-pass 13.37 % of ODR; accel without a filter), at 224.2 Hz
// (both sensors on: the gyroscope's rate). INT1 stays off (high-Z, pulled up), its interrupt too: no edges are
// counted and motion does not wake the board. Fast waits: begin/end run from a screen's update
bool halo_imu_begin() {
  if (imu_live) return true;
  if (!imu) imu = halo_i2c(0x6B);
  const uint8_t who = imu ? imu_reg(0x00) : 0;
  if (who != 0x05) return LOG("imu: QMI8658 not found (who am i 0x%02x)\n", who), false;
  if (imu_steps) steps_poll();      // the steps so far (the pedometer stops while the data run)
  halo_i2c_write(imu, 0x08, 0x00);  // CTRL7: sensors off
  halo_i2c_write(imu, 0x02, 0x40);  // CTRL1: address auto-increment, little-endian, INT pins off
  halo_i2c_write(imu, 0x09, 0x00);  // CTRL8: no motion engines (tap, pedometer — a previous firmware may have left them)
  halo_i2c_write(imu, 0x0B, 0x00);  // CAL1_L = 0: wake-on-motion off (also when it was not on: harmless)
  const bool done = imu_wom_cmd(20, 1);
  halo_i2c_write(imu, 0x03, 0x25);  // CTRL2: ±8 g, 250 Hz (224.2 with the gyroscope)
  halo_i2c_write(imu, 0x04, 0x55);  // CTRL3: ±512 °/s, 224.2 Hz
  halo_i2c_write(imu, 0x06, 0x70);  // CTRL5: gyro low-pass on, mode 3 (13.37 % of ODR ≈ 30 Hz); accel — none
  halo_i2c_write(imu, 0x08, 0x03);  // CTRL7: accelerometer + gyroscope
  imu_live = true, imu_live_us = esp_timer_get_time();
  LOG("imu: accel + gyro on (224 Hz)%s\n", done ? "" : ", wake-on-motion exit NOT confirmed");
  return true;
}

bool halo_imu_read(HaloImu &out) {
  // The gyroscope turns on in 150 ms + 3 samples (datasheet, table 8): until then its registers are not data
  if (!imu_live || esp_timer_get_time() - imu_live_us < 170000) return false;
  uint8_t b[14];
  if (!halo_i2c_read(imu, 0x33, b, sizeof(b))) return false;  // TEMP_L, TEMP_H, AX_L … GZ_H, little-endian
  out.temp = (int8_t)b[1] + b[0] * (1.0f / 256);                // TEMP_H — целые °C, TEMP_L — доли
  int16_t v[6];
  for (int i = 0; i < 6; i++) v[i] = (int16_t)(b[2 + 2 * i] | b[3 + 2 * i] << 8);
  out.ax = v[0] * (1.0f / 4096), out.ay = v[1] * (1.0f / 4096), out.az = v[2] * (1.0f / 4096);  // 8 g / 32768
  out.gx = v[3] * (1.0f / 64), out.gy = v[4] * (1.0f / 64), out.gz = v[5] * (1.0f / 64);  // 512 °/s / 32768
  return true;
}

void halo_imu_end() {
  if (!imu_live) return;
  imu_live = false;
  if (!imu_mg) {  // halo_motion_begin was not called: just sensors off
    halo_i2c_write(imu, 0x08, 0x00);
    LOG("imu: off\n");
    return;
  }
  const bool done = imu_rest(20, 1);
  // INT1 starts high again, as the pull-up kept it: no edge. The board was in a hand until now — as if it moved
  // (motion wakes only after 1.5 s of quiet)
  LOG("imu: back to %s %d mg%s\n", imu_steps ? "the pedometer" : "wake-on-motion", imu_mg,
      done ? "" : ", settings NOT confirmed");
}

#endif  // HALO_BOARD_LCD146
