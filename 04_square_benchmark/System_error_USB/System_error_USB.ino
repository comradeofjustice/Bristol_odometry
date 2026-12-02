/*
 * System_error_USB - the Exercise 4 rectangle (same path and controller as
 * ../System_error), run WITHOUT any cable or Wi-Fi: every run is saved in the
 * StampC3's flash memory and read out later over USB with read_runs.py.
 * ------------------------------------------------------------------
 * EXPERIMENT SETTING (change, upload):
 *   LOOP_DIRECTION = +1  anticlockwise (CCW, 逆时针): start facing right along the bottom edge
 *   LOOP_DIRECTION = -1  clockwise     (CW,  顺时针): start facing up along the left edge
 *
 * One trial: batteries on, place the robot on the bottom-left corner, switch
 * on. 10 s countdown (blue, last 3 s yellow + beeps), 0.5 s still, the
 * rectangle (green, cyan pauses), 1 s still. The run is then written to flash
 * as /sq_<dir>_t<trial>.csv. LED afterwards: GREEN = saved, RED = not saved
 * (flash full, or the motors never moved). Switch off, put the robot back,
 * switch on for the next trial. Flash keeps the runs when the power is off.
 *
 * Reading out: plug the USB cable in and run  python3 read_runs.py  - it stops
 * a countdown (so the robot never drives while connected), downloads every
 * stored run into logs/ and, with --erase, clears the flash afterwards.
 * Serial commands (115200 baud): any key during the countdown = stay put;
 * l = list runs, d = send all runs, e then y = erase all runs.
 *
 * Path and controller (unchanged): 321 x 217 mm, r = 16.36 mm, B = 83.48 mm;
 * straight sides with left/right counts kept equal, 90 deg on-the-spot turns
 * with left + right kept at 0, 0.4 s still after every segment. Odometry is
 * the Euler update of OdometryModel.cpp; the STOP line gives its final pose.
 * CSV columns (20 ms rows):
 *   run,time_ms,segment,left_pwm,right_pwm,left_counts,right_counts,x_mm,y_mm,theta_rad
 * Trial numbers are kept in flash, separately for CW and CCW.
 */

#include <stdarg.h>
#include <math.h>
#include <esp_random.h>
#include <Preferences.h>
#include <LittleFS.h>
#include "Robot.h"
#include "TaskTimer.h"

// ======================= EXPERIMENT SETTING ==============================
const int   LOOP_DIRECTION = -1;      // +1 = 逆时针 CCW,  -1 = 顺时针 CW
const float RECT_LENGTH_MM = 321.0f;  // long side of the rectangle (32.1 cm)
const float RECT_WIDTH_MM  = 217.0f;  // short side (21.7 cm)
// =========================================================================

// ---------------- calibrated geometry (Exercises 2 and 3) ----------------
const float WHEEL_RADIUS_MM     = 16.36f;
const float WHEEL_SEPARATION_MM = 83.48f;
const float ENCODER_CPR         = 358.3f;

// ------------------------- settings you can tune -------------------------
const float MIN_PWM          = 25.0f;   // lowest |PWM| that still moves the robot
const float MAX_PWM_STRAIGHT = 40.0f;
const float MAX_PWM_TURN     = 35.0f;
const float K_DIST           = 0.3f;    // PWM per count still to go (slow-down)
const float K_SYNC           = 0.5f;    // straight: PWM per count of (L - R)
const float K_SYNC_TURN      = 0.5f;    // turn: PWM per count of (L + R)
const float MAX_CORRECTION   = 10.0f;
const unsigned long RAMP_MS        = 200;    // soft start of every segment
const unsigned long SETTLE_MS      = 400;    // still time after every segment
const unsigned long SEGMENT_TIMEOUT_MS = 8000;
const unsigned long START_DELAY_MS = 10000;
const unsigned long PRE_ROLL_MS    = 500;
const unsigned long POST_ROLL_MS   = 1000;
const unsigned long CONTROL_INTERVAL_MS = 10;
const unsigned long LOG_INTERVAL_MS     = 20;
const int MAX_STORED_ROWS = 2000;            // 2000 x 20 ms = 40 s of record
const int  TRIALS_ALREADY_DONE = 1;           // numbering continues at trial 2
const bool RESET_TRIAL_COUNTERS = false;     // true once to restart at trial 1
// -------------------------------------------------------------------------

Robot_c robot;
TaskTimer_c control_timer(CONTROL_INTERVAL_MS);
TaskTimer_c log_timer(LOG_INTERVAL_MS);
Preferences prefs;

enum State { WAITING, PRE_ROLL, MOVING, SETTLING, POST_ROLL, STOPPED };
State state = WAITING;

enum SegType { SEG_STRAIGHT, SEG_TURN };
struct Segment { SegType type; float value; };   // mm or degrees
Segment segments[8];
const int N_SEGMENTS = 8;
int seg_index = 0;                 // 0..7 while moving
int seg_label = 0;                 // value written to the CSV (0..9)

unsigned long boot_ms = 0, start_ms = 0, seg_start_ms = 0, settle_start_ms = 0;
unsigned long motors_off_ms = 0;
int last_countdown_s = -1;
int run_num = 0;
int trial_num = 0;
int32_t start_left = 0, start_right = 0;       // counts at run start
int32_t seg_left0 = 0, seg_right0 = 0;         // counts (since run start) at segment start
int32_t prev_left = 0, prev_right = 0;         // for the odometry update
float seg_target_counts = 0.0f;                // > 0, per wheel
float left_pwm = 0.0f, right_pwm = 0.0f;
float odom_x = 0.0f, odom_y = 0.0f, odom_theta = 0.0f;
const char* end_reason = "";

struct StoredRow {
  uint32_t time_ms;
  uint8_t segment;
  int16_t left_pwm_x10, right_pwm_x10;
  int32_t left_counts, right_counts;
  float x, y, theta;
};
StoredRow stored_rows[MAX_STORED_ROWS];
int stored_count = 0;
bool stored_overflow = false;
uint32_t boot_id = 0;
char start_line[260];
char motors_off_line[120];
char stop_line[220];
bool run_finished = false;
bool fs_ok = false;
bool service_mode = false;             // a laptop is talking to us: never drive
bool erase_armed = false;
unsigned long last_ready_ms = 0;

const char* CSV_HEADER =
  "run,time_ms,segment,left_pwm,right_pwm,left_counts,right_counts,x_mm,y_mm,theta_rad\n";

bool robotMoving() { return state == PRE_ROLL || state == MOVING || state == SETTLING || state == POST_ROLL; }

void logLine(const char* line) { if (!robotMoving()) Serial.print(line); }

void logPrintf(const char* format, ...) {
  char buffer[260];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  logLine(buffer);
}

void showStateLED() {
  if (state == WAITING)        robot.setLED(0, 0, 255, 40);    // blue
  else if (state == PRE_ROLL)  robot.setLED(255, 200, 0, 40);  // yellow
  else if (state == MOVING)    robot.setLED(0, 255, 0, 40);    // green
  else if (state == SETTLING)  robot.setLED(0, 120, 120, 40);  // cyan
  else                         robot.setLED(255, 0, 0, 40);    // red
}

void buildSegments() {
  float first  = (LOOP_DIRECTION > 0) ? RECT_LENGTH_MM : RECT_WIDTH_MM;
  float second = (LOOP_DIRECTION > 0) ? RECT_WIDTH_MM : RECT_LENGTH_MM;
  float turn = (LOOP_DIRECTION > 0) ? 90.0f : -90.0f;
  for (int i = 0; i < 4; i++) {
    segments[2 * i].type = SEG_STRAIGHT;
    segments[2 * i].value = (i % 2 == 0) ? first : second;
    segments[2 * i + 1].type = SEG_TURN;
    segments[2 * i + 1].value = turn;
  }
}

// The trial number is only used up when a run is saved (commitTrialNumber),
// so runs that fail (batteries off, cancelled) do not leave gaps.
const char* trialKey() { return (LOOP_DIRECTION > 0) ? "trial_ccw" : "trial_cw"; }

void nextTrialNumber() {
  prefs.begin("rect_flash", false);
  if (RESET_TRIAL_COUNTERS) prefs.clear();
  // trial 1 of each direction was already run with the Wi-Fi version
  trial_num = prefs.getInt(trialKey(), TRIALS_ALREADY_DONE) + 1;
  prefs.end();
}

void commitTrialNumber() {
  prefs.begin("rect_flash", false);
  prefs.putInt(trialKey(), trial_num);
  prefs.end();
}

float countsPerMm() { return ENCODER_CPR / (2.0f * PI * WHEEL_RADIUS_MM); }

void startSegment(unsigned long now, int32_t left_counts, int32_t right_counts) {
  const Segment &s = segments[seg_index];
  seg_left0 = left_counts;
  seg_right0 = right_counts;
  seg_start_ms = now;
  seg_label = seg_index + 1;
  if (s.type == SEG_STRAIGHT) {
    seg_target_counts = s.value * countsPerMm();
  } else {
    float arc_mm = fabsf(s.value) * PI / 180.0f * (WHEEL_SEPARATION_MM / 2.0f);
    seg_target_counts = arc_mm * countsPerMm();
  }
  state = MOVING;
  showStateLED();
}

void startRun(unsigned long now) {
  robot.getEncoders();
  start_left = robot.getLeftEncoderCount();
  start_right = robot.getRightEncoderCount();
  start_ms = now;
  run_num++;
  prev_left = prev_right = 0;
  odom_x = odom_y = odom_theta = 0.0f;
  seg_index = 0;
  seg_label = 0;
  stored_count = 0;
  stored_overflow = false;
  run_finished = false;
  state = PRE_ROLL;
  showStateLED();
  snprintf(start_line, sizeof(start_line),
           "# START boot=%08lx run=%d test=square dir=%s trial=%d length_mm=%.1f width_mm=%.1f "
           "r_mm=%.2f B_mm=%.2f max_pwm=%.0f/%.0f k_sync=%.2f/%.2f settle_ms=%lu",
           (unsigned long)boot_id, run_num, LOOP_DIRECTION > 0 ? "ccw" : "cw", trial_num,
           RECT_LENGTH_MM, RECT_WIDTH_MM, WHEEL_RADIUS_MM, WHEEL_SEPARATION_MM,
           MAX_PWM_STRAIGHT, MAX_PWM_TURN, K_SYNC, K_SYNC_TURN, SETTLE_MS);
  // nothing is printed while moving; the run is written to flash afterwards
}

void stopMotors() {
  robot.setMotorPWM(0, 0);
  left_pwm = right_pwm = 0.0f;
}

void endMotion(unsigned long now, const char* reason) {
  stopMotors();
  end_reason = reason;
  motors_off_ms = now;
  seg_label = 9;
  state = POST_ROLL;
  showStateLED();
  robot.playTone(880, 150);
  snprintf(motors_off_line, sizeof(motors_off_line),
           "# MOTORS_OFF boot=%08lx run=%d time_ms=%lu reason=%s segments_done=%d",
           (unsigned long)boot_id, run_num, now - start_ms, reason, seg_index);
}

void updateOdometry(int32_t left_counts, int32_t right_counts) {
  float mm_per_count = 1.0f / countsPerMm();
  float sl = (left_counts - prev_left) * mm_per_count;
  float sr = (right_counts - prev_right) * mm_per_count;
  prev_left = left_counts;
  prev_right = right_counts;
  float ds = 0.5f * (sl + sr);
  odom_x += ds * cosf(odom_theta);
  odom_y += ds * sinf(odom_theta);
  odom_theta += (sr - sl) / WHEEL_SEPARATION_MM;
}

// One control step of the current segment.
void driveSegment(unsigned long now, int32_t left_counts, int32_t right_counts) {
  const Segment &s = segments[seg_index];
  int32_t dl = left_counts - seg_left0;
  int32_t dr = right_counts - seg_right0;
  float sign = (s.value >= 0.0f) ? 1.0f : -1.0f;   // straight: always +; turn: +CCW / -CW
  float progress, max_pwm, correction;

  if (s.type == SEG_STRAIGHT) {
    progress = 0.5f * (float)(dl + dr);
    max_pwm = MAX_PWM_STRAIGHT;
    correction = K_SYNC * (float)(dl - dr);          // left ahead -> slow left
  } else {
    progress = 0.5f * sign * (float)(dr - dl);
    max_pwm = MAX_PWM_TURN;
    correction = K_SYNC_TURN * (float)(dl + dr);     // centre drifting -> shift both
  }
  float remaining = seg_target_counts - progress;

  if (remaining <= 0.0f) {                           // segment done
    stopMotors();
    state = SETTLING;
    settle_start_ms = now;
    showStateLED();
    robot.playTone(660, 40);
    return;
  }
  if (now - seg_start_ms >= SEGMENT_TIMEOUT_MS) {
    endMotion(now, "timeout");
    return;
  }

  float magnitude = K_DIST * remaining;
  if (magnitude > max_pwm) magnitude = max_pwm;
  if (magnitude < MIN_PWM) magnitude = MIN_PWM;
  unsigned long t = now - seg_start_ms;
  if (t < RAMP_MS) magnitude = MIN_PWM + (magnitude - MIN_PWM) * (float)t / (float)RAMP_MS;
  if (correction > MAX_CORRECTION) correction = MAX_CORRECTION;
  if (correction < -MAX_CORRECTION) correction = -MAX_CORRECTION;

  if (s.type == SEG_STRAIGHT) {
    left_pwm = magnitude - correction;
    right_pwm = magnitude + correction;
  } else {
    left_pwm = -sign * magnitude - correction;
    right_pwm = sign * magnitude - correction;
  }
  robot.setMotorPWM(left_pwm, right_pwm);
}

void formatRow(const StoredRow &r, char* out, size_t len) {
  snprintf(out, len, "%d,%lu,%u,%.1f,%.1f,%ld,%ld,%.2f,%.2f,%.5f\n",
           run_num, (unsigned long)r.time_ms, (unsigned)r.segment,
           r.left_pwm_x10 / 10.0f, r.right_pwm_x10 / 10.0f,
           (long)r.left_counts, (long)r.right_counts, r.x, r.y, r.theta);
}

void storeAndPrintRow(unsigned long elapsed, int32_t left_counts, int32_t right_counts) {
  StoredRow r;
  r.time_ms = elapsed;
  r.segment = (uint8_t)seg_label;
  r.left_pwm_x10 = (int16_t)lroundf(left_pwm * 10.0f);
  r.right_pwm_x10 = (int16_t)lroundf(right_pwm * 10.0f);
  r.left_counts = left_counts;
  r.right_counts = right_counts;
  r.x = odom_x; r.y = odom_y; r.theta = odom_theta;
  if (stored_count < MAX_STORED_ROWS) stored_rows[stored_count++] = r;
  else stored_overflow = true;
}

// ----------------------------- flash storage ------------------------------
int countRuns() {
  if (!fs_ok) return 0;
  int n = 0;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) { n++; f = root.openNextFile(); }
  return n;
}

// Writes the finished run to /sq_<dir>_t<trial>.csv. Returns true when saved.
bool saveRun() {
  if (!fs_ok) return false;
  size_t need = (size_t)stored_count * 72 + 2048;
  if (LittleFS.totalBytes() - LittleFS.usedBytes() < need) return false;
  char path[40];
  snprintf(path, sizeof(path), "/sq_%s_t%d.csv", LOOP_DIRECTION > 0 ? "ccw" : "cw", trial_num);
  File f = LittleFS.open(path, "w");
  if (!f) return false;
  char line[300];
  f.printf("%s%s\n", start_line, stored_overflow ? " buffer_full=1" : "");
  f.print(CSV_HEADER);
  for (int i = 0; i < stored_count; i++) {
    formatRow(stored_rows[i], line, sizeof(line));
    f.print(line);
  }
  f.printf("%s\n%s\n", motors_off_line, stop_line);
  f.close();
  return true;
}

void listRuns() {
  Serial.printf("# LIST %d runs, flash used %u of %u bytes\n", countRuns(),
                fs_ok ? (unsigned)LittleFS.usedBytes() : 0u, fs_ok ? (unsigned)LittleFS.totalBytes() : 0u);
  if (!fs_ok) return;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) {
    Serial.printf("#   %s  %u bytes\n", f.name(), (unsigned)f.size());
    f = root.openNextFile();
  }
}

// Sends every stored run: "# FILE <name> <bytes>", its lines, "# EOF".
void dumpRuns() {
  Serial.printf("# DUMP %d runs\n", countRuns());
  if (fs_ok) {
    File root = LittleFS.open("/");
    File f = root.openNextFile();
    uint8_t buf[256];
    while (f) {
      Serial.printf("# FILE %s %u\n", f.name(), (unsigned)f.size());
      while (f.available()) {
        size_t n = f.read(buf, sizeof(buf));
        Serial.write(buf, n);
      }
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

// Laptop commands. Any byte stops a pending countdown (service mode).
void checkCommands() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (state == WAITING && !service_mode) {
      service_mode = true;
      robot.setLED(0, 0, 255, 40);
      Serial.println("# SERVICE mode - the robot will not drive until it is switched off and on again");
    }
    if (c == 'l' || c == 'L') listRuns();
    else if (c == 'd' || c == 'D') dumpRuns();
    else if (c == 'e' || c == 'E') { erase_armed = true; Serial.println("# send y to erase ALL stored runs"); }
    else if ((c == 'y' || c == 'Y') && erase_armed) { erase_armed = false; eraseRuns(); }
    else if (c != '\n' && c != '\r') erase_armed = false;
  }
}

void setup() {
  Serial.begin(115200);
  fs_ok = LittleFS.begin(true);         // formats the flash area the first time
  robot.initialise();
  showStateLED();
  boot_id = esp_random();
  buildSegments();
  nextTrialNumber();
  // never overwrite a stored run (e.g. after RESET_TRIAL_COUNTERS)
  char path[40];
  while (fs_ok) {
    snprintf(path, sizeof(path), "/sq_%s_t%d.csv", LOOP_DIRECTION > 0 ? "ccw" : "cw", trial_num);
    if (!LittleFS.exists(path)) break;
    trial_num++;
  }
  start_line[0] = motors_off_line[0] = stop_line[0] = '\0';
  Serial.printf("# BOOT System_error_USB %s trial %d, %d runs in flash%s - any key = stay put\n",
                LOOP_DIRECTION > 0 ? "CCW" : "CW", trial_num, countRuns(), fs_ok ? "" : " (FLASH ERROR)");
  boot_ms = millis();
}

void loop() {
  unsigned long now = millis();

  if (!robotMoving()) checkCommands();   // serial only while standing still

  if (service_mode || state == STOPPED) {
    if (now - last_ready_ms >= 5000) {
      last_ready_ms = now;
      Serial.printf("# READY %d runs stored - l = list, d = send all, e + y = erase\n", countRuns());
    }
    return;
  }

  if (state == WAITING) {
    unsigned long waited = now - boot_ms;
    if (waited >= START_DELAY_MS) {
      startRun(now);
    } else {
      int remaining_s = (int)((START_DELAY_MS - waited + 999) / 1000);
      if (remaining_s != last_countdown_s) {
        last_countdown_s = remaining_s;
        logPrintf("# starting in %d s (%s rectangle %.0f x %.0f mm, trial %d)\n", remaining_s,
                  LOOP_DIRECTION > 0 ? "CCW" : "CW", RECT_LENGTH_MM, RECT_WIDTH_MM, trial_num);
        if (remaining_s <= 3) {
          robot.setLED(255, 200, 0, 40);
          robot.playTone(440, 40);
        }
      }
    }
    return;
  }
  if (!control_timer.isReady(now)) return;
  control_timer.resetTimer(now);
  unsigned long elapsed = now - start_ms;

  robot.getEncoders();
  int32_t left_counts = robot.getLeftEncoderCount() - start_left;
  int32_t right_counts = robot.getRightEncoderCount() - start_right;
  updateOdometry(left_counts, right_counts);

  if (state == PRE_ROLL && elapsed >= PRE_ROLL_MS) {
    robot.playTone(660, 50);
    startSegment(now, left_counts, right_counts);
  } else if (state == MOVING) {
    driveSegment(now, left_counts, right_counts);
  } else if (state == SETTLING && now - settle_start_ms >= SETTLE_MS) {
    seg_index++;
    if (seg_index >= N_SEGMENTS) {
      endMotion(now, "done");
    } else {
      startSegment(now, left_counts, right_counts);
    }
  }

  bool finished = (state == POST_ROLL && now - motors_off_ms >= POST_ROLL_MS);
  if (log_timer.isReady(now) || finished) {
    log_timer.resetTimer(now);
    storeAndPrintRow(elapsed, left_counts, right_counts);
  }

  if (finished) {
    // Heading change wrapped to (-180, 180]: 0 means "facing the start direction".
    float wrapped = fmodf(odom_theta * 180.0f / PI, 360.0f);
    if (wrapped > 180.0f) wrapped -= 360.0f;
    if (wrapped <= -180.0f) wrapped += 360.0f;
    snprintf(stop_line, sizeof(stop_line),
             "# STOP boot=%08lx run=%d time_ms=%lu dir=%s trial=%d reason=%s "
             "odom_x_mm=%.2f odom_y_mm=%.2f odom_theta_deg=%.2f odom_dtheta_wrapped_deg=%.2f",
             (unsigned long)boot_id, run_num, elapsed, LOOP_DIRECTION > 0 ? "ccw" : "cw",
             trial_num, end_reason, odom_x, odom_y, odom_theta * 180.0f / PI, wrapped);
    state = STOPPED;
    run_finished = true;
    // A run in which the wheels never turned (e.g. batteries off) is not kept.
    bool moved = stored_count > 0 &&
                 (stored_rows[stored_count - 1].left_counts != 0 || stored_rows[stored_count - 1].right_counts != 0);
    bool saved = moved && saveRun();
    if (saved) {
      commitTrialNumber();
      robot.setLED(0, 255, 0, 40);      // green: saved
      robot.playTone(990, 80);
    } else {
      robot.setLED(255, 0, 0, 40);      // red: not saved
      robot.playTone(220, 400);
    }
    Serial.printf("%s\n# %s\n", stop_line, saved ? "SAVED to flash" : (moved ? "NOT SAVED - flash full" : "NOT SAVED - the wheels did not move (batteries on?)"));
    last_ready_ms = now;
  }
}
