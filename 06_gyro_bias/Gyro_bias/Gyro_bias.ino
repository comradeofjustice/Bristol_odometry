/*
 * Gyro_bias - Exercise 5: gyroscope bias and heading drift (3Pi+ / StampC3).
 * ------------------------------------------------------------------------
 * Untethered like System_error_USB: every record is stored in the StampC3's
 * flash and read out afterwards with  python3 read_runs.py  (USB cable).
 *
 * EXPERIMENT SETTING (change, upload):
 *   TEST_MODE = AXIS_CHECK  USB connected, motors off. Streams the three raw gyro
 *                           axes live (Serial Monitor / Serial Plotter, 115200).
 *                           Turn the robot by hand to find the yaw axis and sign.
 *   TEST_MODE = STATIONARY  waits WARMUP_S after power-on, then records
 *                           STATIONARY_RECORD_S of every IMU sample, robot still.
 *   TEST_MODE = TURN        waits WARMUP_S, then: 5 s still (this trial's own gyro
 *                           bias is measured here), beep, on-the-spot turn of
 *                           TURN_DEG (encoder closed loop, + = anticlockwise,
 *                           - = clockwise), 3 s still. Every IMU sample is kept.
 *                           STOP line: gyro_prebias_deg = turn integrated after
 *                           subtracting the bias of the still_before window.
 *
 * Each record is one file /gyro_<condition>_t<trial>.csv, condition =
 * stationary / anticlockwise / clockwise; trial numbers are kept per condition.
 * Columns (one row per fresh IMU sample, ~104 Hz):
 *   test_name,trial_num,condition,controller_time_ms,imu_time_us,imu_sequence,
 *   gyro_x_raw,gyro_y_raw,gyro_z_raw,yaw_rate_dps,left_encoder_count,
 *   right_encoder_count,odometry_theta_rad,phase
 * yaw_rate_dps = GYRO_YAW_SIGN * raw(GYRO_YAW_AXIS) * 0.00875, NOT bias-corrected
 * (bias removal and integration are done afterwards in analysis/gyro_analysis.py).
 * controller_time_ms (millis when the row was taken) and imu_time_us (the IMU
 * class's timestamp after the I2C read) are kept separately, as the brief asks.
 *
 * LED: blue = waiting / warm-up (yellow + beeps in the last 3 s), purple =
 * stationary recording (do not touch!), green = turning, cyan = still phases,
 * then GREEN = saved, RED = not saved (IMU missing, flash full, wheels did not move).
 * Any key on the USB serial during the waiting time = stay put (service mode):
 * l = list, d = send all, e then y = erase.
 */
#include <Arduino.h>
#include <Preferences.h>
#include <LittleFS.h>
#include "Robot.h"
#include "RobotIMU.h"
#include "TaskTimer.h"

// ========================== EXPERIMENT SETTING ===========================
enum TestMode { AXIS_CHECK, STATIONARY, TURN };
const TestMode TEST_MODE = TURN;
const int   TURN_DIRECTION = +1;            // -1 = 顺时针 clockwise,  +1 = 逆时针 anticlockwise
const float TURN_SIZE_DEG  = 90.0f;         // size of the turn (always positive)
const unsigned long WARMUP_S = 15;          // power-on to start of recording (>= 10)
const unsigned long STATIONARY_RECORD_S = 25;
const float TURN_DEG = TURN_DIRECTION * TURN_SIZE_DEG;   // + anticlockwise, - clockwise
const int GYRO_YAW_AXIS = 2;                // 0 = x, 1 = y, 2 = z  (check in AXIS_CHECK)
const int GYRO_YAW_SIGN = +1;               // +1 if anticlockwise (seen from above) reads positive
// =========================================================================

// calibrated geometry (Exercises 2 and 3) - frozen
const float WHEEL_RADIUS_MM     = 16.36f;
const float WHEEL_SEPARATION_MM = 83.48f;
const float ENCODER_CPR         = 358.3f;

// turn controller (same as the rectangle / Rotate sketches)
const float MIN_PWM = 25.0f, MAX_PWM_TURN = 35.0f, K_DIST = 0.3f, K_SYNC_TURN = 0.5f, MAX_CORRECTION = 10.0f;
const unsigned long RAMP_MS = 200, TURN_TIMEOUT_MS = 10000;
const unsigned long STILL_BEFORE_MS = 5000, STILL_AFTER_MS = 3000;   // still_before = this trial's bias window
const unsigned long BIAS_SKIP_MS = 500;   // first 0.5 s of still_before not used for the bias
const unsigned long CONTROL_INTERVAL_MS = 10;
const int MAX_ROWS = 3600;                   // 3600 / 104 Hz = 34.6 s
const bool RESET_TRIAL_COUNTERS = false;

Robot_c robot;
RobotIMU_c imu;
TaskTimer_c control_timer(CONTROL_INTERVAL_MS);
Preferences prefs;

enum State { WAITING, STILL_BEFORE, TURNING, STILL_AFTER, RECORD_STATIONARY, STOPPED };
State state = WAITING;
enum Phase : uint8_t { PH_STATIONARY, PH_STILL_BEFORE, PH_TURNING, PH_STILL_AFTER };
const char* PHASE_NAME[] = { "stationary", "still_before", "turning", "still_after" };

struct Row {
  uint32_t ctrl_ms, imu_us, seq;
  int16_t g[3];
  int32_t left, right;
  float theta;
  uint8_t phase;
};
Row rows[MAX_ROWS];
int n_rows = 0;
bool overflow = false;

bool imu_ok = false, fs_ok = false, service_mode = false, erase_armed = false;
unsigned long boot_ms = 0, rec_start_ms = 0, phase_start_ms = 0, last_ready_ms = 0, last_print_ms = 0;
int last_countdown_s = -1;
int trial_num = 0;
int32_t start_left = 0, start_right = 0, left_counts = 0, right_counts = 0, prev_left = 0, prev_right = 0;
float odom_theta = 0.0f, target_counts = 0.0f;
const char* end_reason = "done";
char start_line[300], stop_line[300];

const char* condition() {
  if (TEST_MODE == STATIONARY) return "stationary";
  return TURN_DEG >= 0.0f ? "anticlockwise" : "clockwise";
}
float countsPerMm() { return ENCODER_CPR / (2.0f * PI * WHEEL_RADIUS_MM); }
bool recording() { return state == STILL_BEFORE || state == TURNING || state == STILL_AFTER || state == RECORD_STATIONARY; }

// ------------------------------ trial numbers -----------------------------
void loadTrialNumber() {
  prefs.begin("gyro", false);
  if (RESET_TRIAL_COUNTERS) prefs.clear();
  trial_num = prefs.getInt(condition(), 0) + 1;
  prefs.end();
  char path[48];
  while (fs_ok) {                             // never overwrite a stored record
    snprintf(path, sizeof(path), "/gyro_%s_t%d.csv", condition(), trial_num);
    if (!LittleFS.exists(path)) break;
    trial_num++;
  }
}
void commitTrialNumber() {
  prefs.begin("gyro", false);
  prefs.putInt(condition(), trial_num);
  prefs.end();
}

// ------------------------------ acquisition -------------------------------
void readEncoders() {
  robot.getEncoders();
  left_counts = robot.getLeftEncoderCount() - start_left;
  right_counts = robot.getRightEncoderCount() - start_right;
  float mm_per_count = 1.0f / countsPerMm();
  float sl = (left_counts - prev_left) * mm_per_count;
  float sr = (right_counts - prev_right) * mm_per_count;
  prev_left = left_counts;
  prev_right = right_counts;
  odom_theta += (sr - sl) / WHEEL_SEPARATION_MM;   // heading only: the robot turns on the spot
}

Phase currentPhase() {
  if (state == STILL_BEFORE) return PH_STILL_BEFORE;
  if (state == TURNING) return PH_TURNING;
  if (state == STILL_AFTER) return PH_STILL_AFTER;
  return PH_STATIONARY;
}

float yawRate(const int16_t* g) { return GYRO_YAW_SIGN * RobotIMU_c::gyroscopeToDegreesPerSecond(g[GYRO_YAW_AXIS]); }

void pollIMU(unsigned long now) {
  if (!imu_ok || !(imu.isSampleReady() && imu.read())) return;
  if (!recording()) return;
  if (n_rows >= MAX_ROWS) { overflow = true; return; }
  const RobotIMUSample_t &s = imu.getSample();
  Row &r = rows[n_rows++];
  r.ctrl_ms = now - rec_start_ms;
  r.imu_us = s.timestamp_us;
  r.seq = s.sequence;
  for (int i = 0; i < 3; i++) r.g[i] = s.gyroscope[i];
  r.left = left_counts;
  r.right = right_counts;
  r.theta = odom_theta;
  r.phase = currentPhase();
}

// ------------------------------- the turn ---------------------------------
void stopMotors() { robot.setMotorPWM(0, 0); }

void driveTurn(unsigned long now) {
  float sign = TURN_DEG >= 0.0f ? 1.0f : -1.0f;
  float progress = 0.5f * sign * (float)(right_counts - left_counts);
  float remaining = target_counts - progress;
  if (remaining <= 0.0f || now - phase_start_ms >= TURN_TIMEOUT_MS) {
    if (remaining > 0.0f) end_reason = "timeout";
    stopMotors();
    state = STILL_AFTER;
    phase_start_ms = now;
    robot.setLED(0, 120, 120, 40);
    return;
  }
  float magnitude = K_DIST * remaining;
  if (magnitude > MAX_PWM_TURN) magnitude = MAX_PWM_TURN;
  if (magnitude < MIN_PWM) magnitude = MIN_PWM;
  unsigned long t = now - phase_start_ms;
  if (t < RAMP_MS) magnitude = MIN_PWM + (magnitude - MIN_PWM) * (float)t / (float)RAMP_MS;
  float correction = K_SYNC_TURN * (float)(left_counts + right_counts);
  if (correction > MAX_CORRECTION) correction = MAX_CORRECTION;
  if (correction < -MAX_CORRECTION) correction = -MAX_CORRECTION;
  robot.setMotorPWM(-sign * magnitude - correction, sign * magnitude - correction);
}

// ------------------------------ start / finish ----------------------------
void startRecord(unsigned long now) {
  robot.getEncoders();
  start_left = robot.getLeftEncoderCount();
  start_right = robot.getRightEncoderCount();
  left_counts = right_counts = prev_left = prev_right = 0;
  odom_theta = 0.0f;
  n_rows = 0;
  overflow = false;
  rec_start_ms = phase_start_ms = now;
  float arc_mm = fabsf(TURN_DEG) * PI / 180.0f * (WHEEL_SEPARATION_MM / 2.0f);
  target_counts = arc_mm * countsPerMm();
  snprintf(start_line, sizeof(start_line),
           "# START test=gyro_bias condition=%s trial=%d warmup_s=%.1f record_s=%lu turn_deg=%.1f "
           "yaw_axis=%c yaw_sign=%+d r_mm=%.2f B_mm=%.2f dps_per_count=0.00875",
           condition(), trial_num, (now - boot_ms) / 1000.0f,
           TEST_MODE == STATIONARY ? STATIONARY_RECORD_S : (STILL_BEFORE_MS + STILL_AFTER_MS) / 1000,
           TEST_MODE == TURN ? TURN_DEG : 0.0f, "xyz"[GYRO_YAW_AXIS], GYRO_YAW_SIGN,
           WHEEL_RADIUS_MM, WHEEL_SEPARATION_MM);
  if (TEST_MODE == STATIONARY) {
    state = RECORD_STATIONARY;
    robot.setLED(128, 0, 128, 40);
  } else {
    state = STILL_BEFORE;
    robot.setLED(0, 120, 120, 40);         // cyan: keep still, bias is being measured
  }
}

void formatRow(const Row &r, char* out, size_t len) {
  snprintf(out, len, "gyro_bias,%d,%s,%lu,%lu,%lu,%d,%d,%d,%.4f,%ld,%ld,%.5f,%s\n",
           trial_num, condition(), (unsigned long)r.ctrl_ms, (unsigned long)r.imu_us, (unsigned long)r.seq,
           r.g[0], r.g[1], r.g[2], yawRate(r.g), (long)r.left, (long)r.right, r.theta, PHASE_NAME[r.phase]);
}

bool saveRecord() {
  if (!fs_ok) return false;
  if (LittleFS.totalBytes() - LittleFS.usedBytes() < (size_t)n_rows * 110 + 2048) return false;
  char path[48];
  snprintf(path, sizeof(path), "/gyro_%s_t%d.csv", condition(), trial_num);
  File f = LittleFS.open(path, "w");
  if (!f) return false;
  f.printf("%s%s\n", start_line, overflow ? " buffer_full=1" : "");
  f.print("test_name,trial_num,condition,controller_time_ms,imu_time_us,imu_sequence,gyro_x_raw,gyro_y_raw,"
          "gyro_z_raw,yaw_rate_dps,left_encoder_count,right_encoder_count,odometry_theta_rad,phase\n");
  char line[200];
  for (int i = 0; i < n_rows; i++) { formatRow(rows[i], line, sizeof(line)); f.print(line); }
  f.printf("%s\n", stop_line);
  f.close();
  return true;
}

void finishRecord(unsigned long now) {
  stopMotors();
  state = STOPPED;
  // On-board check only (uncorrected): sum of yaw_rate * dt over the record.
  double gyro_deg = 0.0;
  int gaps = 0;
  for (int i = 1; i < n_rows; i++) {
    uint32_t dt_us = rows[i].imu_us - rows[i - 1].imu_us;
    if (dt_us > 15000 || rows[i].seq != rows[i - 1].seq + 1) gaps++;
    gyro_deg += yawRate(rows[i - 1].g) * dt_us * 1e-6;
  }
  // Bias from this trial's own still_before window (robot still, before the turn),
  // then the heading change integrated from the end of that window to the end.
  double bsum = 0.0; int bn = 0; int first_turn = n_rows;
  for (int i = 0; i < n_rows; i++) {
    if (rows[i].phase == PH_STILL_BEFORE && rows[i].ctrl_ms >= BIAS_SKIP_MS) { bsum += yawRate(rows[i].g); bn++; }
    if (rows[i].phase != PH_STILL_BEFORE && first_turn == n_rows) first_turn = i;
  }
  double pre_bias = bn > 0 ? bsum / bn : 0.0;
  double gyro_pre = 0.0;
  for (int i = (first_turn > 0 ? first_turn : 1); i < n_rows; i++) {
    uint32_t dt_us = rows[i].imu_us - rows[i - 1].imu_us;
    if (dt_us > 15000 || rows[i].seq != rows[i - 1].seq + 1) continue;
    gyro_pre += (yawRate(rows[i - 1].g) - pre_bias) * dt_us * 1e-6;
  }
  float secs = n_rows > 1 ? (rows[n_rows - 1].imu_us - rows[0].imu_us) * 1e-6f : 0.0f;
  snprintf(stop_line, sizeof(stop_line),
           "# STOP condition=%s trial=%d reason=%s samples=%d duration_s=%.2f mean_rate_hz=%.1f gaps=%d "
           "odom_dtheta_deg=%.2f gyro_uncorrected_deg=%.2f pre_bias_dps=%.4f pre_bias_samples=%d gyro_prebias_deg=%.2f",
           condition(), trial_num, end_reason, n_rows, secs, secs > 0 ? (n_rows - 1) / secs : 0.0f, gaps,
           odom_theta * 180.0f / PI, gyro_deg, pre_bias, bn, TEST_MODE == TURN ? gyro_pre : 0.0);
  bool moved = TEST_MODE == STATIONARY || left_counts != 0 || right_counts != 0;
  bool saved = imu_ok && moved && n_rows > 10 && saveRecord();
  if (saved) {
    commitTrialNumber();
    robot.setLED(0, 255, 0, 40);
    robot.playTone(990, 80);
  } else {
    robot.setLED(255, 0, 0, 40);
    robot.playTone(220, 400);
  }
  Serial.printf("%s\n# %s\n", stop_line,
                saved ? "SAVED to flash" : (!imu_ok ? "NOT SAVED - IMU not detected"
                                         : (!moved ? "NOT SAVED - the wheels did not move (batteries on?)"
                                                   : "NOT SAVED - flash full or record empty")));
  last_ready_ms = now;
}

// ---------------------------- flash read-out -------------------------------
int countRuns() {
  if (!fs_ok) return 0;
  int n = 0;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) { n++; f = root.openNextFile(); }
  return n;
}
void listRuns() {
  Serial.printf("# LIST %d runs, flash used %u of %u bytes\n", countRuns(),
                fs_ok ? (unsigned)LittleFS.usedBytes() : 0u, fs_ok ? (unsigned)LittleFS.totalBytes() : 0u);
  if (!fs_ok) return;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) { Serial.printf("#   %s  %u bytes\n", f.name(), (unsigned)f.size()); f = root.openNextFile(); }
}
void dumpRuns() {
  Serial.printf("# DUMP %d runs\n", countRuns());
  if (fs_ok) {
    File root = LittleFS.open("/");
    File f = root.openNextFile();
    uint8_t buf[256];
    while (f) {
      Serial.printf("# FILE %s %u\n", f.name(), (unsigned)f.size());
      while (f.available()) { size_t n = f.read(buf, sizeof(buf)); Serial.write(buf, n); }
      Serial.println("# EOF");
      f = root.openNextFile();
    }
  }
  Serial.println("# DUMP_END");
}
void eraseRuns() {
  if (!fs_ok) return;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) {
    char path[48];
    snprintf(path, sizeof(path), "/%s", f.name());
    f = root.openNextFile();
    LittleFS.remove(path);
  }
  Serial.printf("# ERASED - %d runs left\n", countRuns());
}
void checkCommands() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (state == WAITING && !service_mode) {
      service_mode = true;
      robot.setLED(0, 0, 255, 40);
      Serial.println("# SERVICE mode - the robot will not record or drive until it is switched off and on again");
    }
    if (c == 'l' || c == 'L') listRuns();
    else if (c == 'd' || c == 'D') dumpRuns();
    else if (c == 'e' || c == 'E') { erase_armed = true; Serial.println("# send y to erase ALL stored runs"); }
    else if ((c == 'y' || c == 'Y') && erase_armed) { erase_armed = false; eraseRuns(); }
    else if (c != '\n' && c != '\r') erase_armed = false;
  }
}

// ------------------------------- axis check --------------------------------
void axisCheck(unsigned long now) {
  if (!imu_ok || !(imu.isSampleReady() && imu.read())) return;
  if (now - last_print_ms < 50) return;           // ~20 lines per second
  last_print_ms = now;
  const RobotIMUSample_t &s = imu.getSample();
  // Serial Plotter shows the three labelled traces; the Monitor shows the numbers.
  Serial.printf("gx_raw:%d,gy_raw:%d,gz_raw:%d,gx_dps:%.4f,gy_dps:%.4f,gz_dps:%.4f\n",
                s.gyroscope[0], s.gyroscope[1], s.gyroscope[2],
                RobotIMU_c::gyroscopeToDegreesPerSecond(s.gyroscope[0]),
                RobotIMU_c::gyroscopeToDegreesPerSecond(s.gyroscope[1]),
                RobotIMU_c::gyroscopeToDegreesPerSecond(s.gyroscope[2]));
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  fs_ok = LittleFS.begin(true);
  robot.initialise();                 // starts the shared I2C bus - no extra Wire.begin()
  imu_ok = imu.initialise();
  if (!imu_ok) Serial.println("Warning: LSM6DS33 IMU was not detected");
  loadTrialNumber();
  robot.setLED(imu_ok ? 0 : 255, 0, imu_ok ? 255 : 0, 40);
  start_line[0] = stop_line[0] = '\0';
  Serial.printf("# BOOT Gyro_bias mode=%s condition=%s trial=%d, %d records in flash%s%s - any key = stay put\n",
                TEST_MODE == AXIS_CHECK ? "AXIS_CHECK" : (TEST_MODE == STATIONARY ? "STATIONARY" : "TURN"),
                condition(), trial_num, countRuns(), fs_ok ? "" : " (FLASH ERROR)", imu_ok ? "" : " (NO IMU)");
  boot_ms = millis();
}

void loop() {
  unsigned long now = millis();

  if (TEST_MODE == AXIS_CHECK) { axisCheck(now); return; }

  pollIMU(now);                         // every loop: keep every fresh sample
  if (!recording()) checkCommands();

  if (service_mode || state == STOPPED) {
    if (now - last_ready_ms >= 5000) {
      last_ready_ms = now;
      Serial.printf("# READY %d records stored - l = list, d = send all, e + y = erase\n", countRuns());
    }
    return;
  }

  if (state == WAITING) {
    unsigned long wait_ms = (WARMUP_S < 10 ? 10 : WARMUP_S) * 1000UL;
    unsigned long waited = now - boot_ms;
    if (!imu_ok) return;                // stays blue/red: nothing to record
    if (waited >= wait_ms) {
      startRecord(now);
    } else {
      int remaining_s = (int)((wait_ms - waited + 999) / 1000);
      if (remaining_s != last_countdown_s) {
        last_countdown_s = remaining_s;
        Serial.printf("# recording starts in %d s (%s, trial %d)\n", remaining_s, condition(), trial_num);
        if (remaining_s <= 3) { robot.setLED(255, 200, 0, 40); robot.playTone(440, 40); }
      }
    }
    return;
  }

  if (!control_timer.isReady(now)) return;
  control_timer.resetTimer(now);
  readEncoders();

  if (state == RECORD_STATIONARY) {
    if (now - rec_start_ms >= STATIONARY_RECORD_S * 1000UL) finishRecord(now);
  } else if (state == STILL_BEFORE) {
    if (now - phase_start_ms >= STILL_BEFORE_MS) {
      state = TURNING;
      phase_start_ms = now;
      robot.setLED(0, 255, 0, 40);
      robot.playTone(660, 40);
    }
  } else if (state == TURNING) {
    driveTurn(now);
  } else if (state == STILL_AFTER) {
    if (now - phase_start_ms >= STILL_AFTER_MS) finishRecord(now);
  }
}
