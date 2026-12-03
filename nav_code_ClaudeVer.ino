/*TEST
  nav_code.ino  -  ENES100 OTV navigation (Data Extraction mission)
  Board: Arduino UNO R4 WiFi

  ROUTE
    1. Wait for the vision system to connect and see the marker.
    2. Work out the start square (top A or bottom B). The pylon is in the other one.
    3. Drive straight toward the pylon, measure its real distance with the
       ultrasonic sensor, then creep in until the hook is over the pylon center.
    4. doMission()  <-- placeholder for the duty-cycle / puck code.
    5. Back away, then go through the two obstacle columns (x = 1.5 and 2.3).
       Before each column, the ultrasonic sensor checks rows (y = 0.5 / 1.0 / 1.5) for a clear one.
    6. Move into the log lane (y = 0.5) in the open zone (the robot is too tall
       for the limbo, per the MS3 report).
    7. Drive over the log into the goal zone and stop.

  SENSORS
    - Vision system (ArUco marker over WiFi): x, y, heading for all navigation.
    - One HC-SR04 ultrasonic sensor (front): finds which rows are clear,
      measures the real pylon distance, and emergency-stops if something is
      directly ahead.

  WHERE THE ROBOT "IS"
    The robot is front-wheel drive with omni wheels at the back, so it spins
    about the middle of the FRONT axle (the "pivot"). The code converts the
    marker position to the pivot position and navigates with that, so turning
    in place doesn't move the point being controlled. All robot dimensions
    below are measured from the pivot.

  HOW MOVEMENT WORKS
    Every move is a straight "leg" parallel to the x or y axis. The robot turns
    once to face the leg's direction, then drives while:
      - holding that heading,
      - steering gently back onto the line if it drifts sideways,
      - stopping when it reaches the end coordinate (not a radius around a
        point, which is what causes circling around a target).
    Every loop has a time limit, so the robot can never get stuck forever.

  BEFORE THE FIRST RUN
    1. Check DRIVER_HAS_ENABLE matches how the motors are actually wired.
    2. Measure MARKER_TO_PIVOT and SENSOR_SIDE_OFFSET on the real robot
       (ROBOT GEOMETRY block). The other dimensions come from the MS3 drawings.
    3. Set BENCH_TEST to 1, upload, and follow the Serial Monitor (9600 baud)
       to set MOTOR1_IS_LEFT / INVERT_LEFT / INVERT_RIGHT. Then set it back to 0.
    4. Upload with BENCH_TEST 0 and read the "Plan" checks printed at startup.
*/

#include "Enes100.h"  // IWYU pragma: keep

// ============================================================================
//                       CONFIGURATION: CHECK BEFORE RUNNING
// ============================================================================

// ---- Mode ----
// 1 = motor/sensor bench test (no vision needed), 0 = run the mission.
#define BENCH_TEST 0

// ---- Vision system ----
const char* TEAM_NAME = "Big Hero 8";
const int   MARKER_ID = 122;
const int   ROOM_NUM  = 1120;

// ---- Motor driver wiring ----
// false = 2-input driver: PWM on one input, the other LOW (how nav_code drove
//         the robot in the field: motor 1 on 11/10, motor 2 on 6/5).
// true  = L298 with enable pins, as in the MS3 report schematic (Fig. 5.2/5.3):
//         EN pin gets the PWM speed, IN pins set direction.
const bool DRIVER_HAS_ENABLE = false;

// Option false (field wiring):
const int MOTOR1_PIN_A = 11;
const int MOTOR1_PIN_B = 10;
const int MOTOR2_PIN_A = 6;
const int MOTOR2_PIN_B = 5;

// Option true (MS3 report, L298 U1):
// WARNING: the report puts ENB on D8, which is NOT a PWM pin on the UNO R4
// (PWM pins are 3, 5, 6, 9, 10, 11). Motor 2 would only run full speed or off
// and the robot could not steer smoothly. Move ENB to a PWM pin (e.g. 9 or 10).
const int L298_ENA = 5;  const int L298_IN1 = 3;  const int L298_IN2 = 4;  // motor 1
const int L298_ENB = 8;  const int L298_IN3 = 6;  const int L298_IN4 = 7;  // motor 2

// Set these with the bench test:
const bool MOTOR1_IS_LEFT = true;   // false if motor 1 is the RIGHT wheel
const bool INVERT_LEFT    = false;  // true if the left wheel spins backwards on "forward"
const bool INVERT_RIGHT   = false;  // true if the right wheel spins backwards on "forward"

// ---- Ultrasonic sensor (one HC-SR04) ----
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// ---- ROBOT GEOMETRY (meters) ----
// From the MS3 drawings (Fig. 6.2/6.3): base 254 mm wide x 203 mm long, front
// drive wheels ~19 mm behind the front edge, omni wheels at the back, hook pad
// ~47 mm ahead of the front edge. Everything is measured from the PIVOT
// (middle of the front axle), except MARKER_TO_PIVOT.
// MEASURE: where the ArUco marker is. This assumes it's at the center of the base.
const float MARKER_TO_PIVOT = 0.083;  // marker center -> pivot, forward (+) along the robot
const float PIVOT_TO_SENSOR = 0.032;  // pivot -> ultrasonic sensor face, forward
// MEASURE: how far the sensor is off the robot's centerline (left or right, either is fine).
// The report had two sensors ~5 cm either side of the hook. Used to correct the
// pylon distance: an off-center sensor sees the curved side of the pylon, not its front.
const float SENSOR_SIDE_OFFSET = 0.05;
const float PIVOT_TO_HOOK   = 0.065;  // pivot -> hook pad center (must end up over the pylon center)
const float PIVOT_TO_BACK   = 0.19;   // pivot -> rear-most point (omni wheels)
const float HALF_WIDTH      = 0.17;   // centerline -> outside of the wheels

// ---- Drive train (MS3 report) ----
// 30 RPM motors, 100 mm wheels -> top speed = 30/60 * pi * 0.100 = 0.157 m/s.
const float TOP_SPEED_MPS = 0.157;

// ---- Route choice ----
// The MS3 report says the OTV is taller than the limbo, so it goes over the log.
// true  = under the limbo (top half, lane y = 1.5). Robot must be < 18.4 cm tall.
// false = over the log (bottom half, lane y = 0.5).
const bool USE_LIMBO = false;

// ---- Speeds (PWM 0-255) ----
// The robot is slow (30 RPM motors), so it runs at full power on most legs and
// only slows down in the last few centimeters.
const int MAX_DRIVE_PWM = 255;
const int MIN_DRIVE_PWM = 120;  // lowest PWM that still moves the robot (tune)
const int CREEP_PWM     = 150;  // final approach to the pylon
const int CROSSING_PWM  = 255;  // over the log: full torque, no slow-down
const int BACKUP_PWM    = 200;
const int MAX_TURN_PWM  = 230;
const int MIN_TURN_PWM  = 120;  // lowest PWM that still rotates the robot (tune)

// ---- Control gains (tune on the floor) ----
const float DRIVE_SLOWDOWN_KP = 2500.0; // PWM per meter remaining (slows in the last ~10 cm of a leg)
const float HEADING_KP        = 120.0;  // PWM of steering per radian of heading error
const float CROSS_TRACK_K     = 2.0;    // radians of heading correction per meter of sideways drift
const float MAX_CROSS_CORR    = 0.35;   // limit on that correction (radians, ~20 deg)
const float TURN_KP           = 150.0;  // PWM per radian when turning in place

// ---- Tolerances ----
const float TURN_TOL       = 0.08;  // rad (~4.5 deg) heading accuracy for turns
const float POS_TOL        = 0.03;  // m, how early a leg may stop
const float REALIGN_ERR    = 0.60;  // rad; if knocked this far off (e.g. by the rumbles), stop and re-turn

// ---- Ultrasonic thresholds (meters) ----
const float SAFETY_STOP    = 0.10;  // emergency stop if something is this close ahead
const float PREDOCK_GAP    = 0.20;  // sensor-to-pylon distance where we stop to measure the pylon
const float SCAN_STANDOFF  = 0.25;  // sensor-to-obstacle-face distance when checking rows
const float ROW_CLEAR_MARGIN = 0.20; // reading must exceed expected-face distance by this to call a row clear

// ---- Timing ----
const unsigned long LOOP_MS          = 40;     // control loop period
const unsigned long LOST_GRACE_MS    = 700;    // keep driving this long if the marker drops out (e.g. under the limbo)
const unsigned long TURN_TIMEOUT_MS  = 10000;
// Leg time limits are worked out from the leg length and TOP_SPEED_MPS (legTimeoutMs()).
const unsigned long CROSS_LOST_MAX_MS  = 2500;   // final crossing: give up if marker lost this long (wall safety)

// ============================================================================
//                    ARENA (from the Arena Details document)
// ============================================================================
const float SITE_X        = 0.55;
const float SITE_Y_TOP    = 1.45;  // square A
const float SITE_Y_BOTTOM = 0.55;  // square B
const float PYLON_RADIUS  = 0.048; // ~95 mm outer diameter

const float COL_X[2]     = {1.5, 2.3};      // obstacle column centers
const float OBST_HALF_W  = 0.10;            // obstacles are 0.2 m wide in x
const float ROW_Y[3]     = {0.5, 1.0, 1.5}; // obstacle row centers
// Rule: 3 obstacles, never more than one per row  ->  every row has exactly one
// obstacle. A row that is clear at column 1 is blocked at column 2 (unless that
// obstacle is the rumble), so at column 2 we try the column-1-blocked rows first.

const float OPEN_X        = 2.95;  // open zone (2.8 - 3.4): where we change into the limbo/log lane
const float LIMBO_LANE_Y  = 1.50;  // center of the gap under the limbo (walls at both ends)
const float LOG_LANE_Y    = 0.50;
const float GOAL_LINE_X   = 3.40;  // goal zone starts here; the WHOLE robot must be past it
// The log (5 cm radius) sits on the line, so the rear must also clear x = 3.45.
const float GOAL_X        = GOAL_LINE_X + PIVOT_TO_BACK + 0.12;

bool visionReady = false;  // set in setup() once the vision system is connected and sees us

// ============================================================================
//                                  TYPES
// ============================================================================
struct Pose {
  float x;
  float y;
  float theta;
};

// Result of a driving leg.
const int LEG_ARRIVED = 0;  // reached the end coordinate
const int LEG_RANGE   = 1;  // stopped because the ultrasonic saw something within stopRange
const int LEG_TIMEOUT = 2;  // ran out of time

// ============================================================================
//                              LOW-LEVEL HELPERS
// ============================================================================

// Drive one H-bridge channel. speed: -255 (full reverse) .. +255 (full forward).
void driveChannel(int pinA, int pinB, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(pinA, speed);
    digitalWrite(pinB, LOW);
  } else if (speed < 0) {
    digitalWrite(pinA, LOW);
    analogWrite(pinB, -speed);
  } else {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
  }
}

// Drive one L298 channel: IN pins set direction, EN pin gets the speed.
void driveL298(int en, int in1, int in2, int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  analogWrite(en, abs(speed));
}

// Drive motor 1 or 2, whichever driver wiring is in use.
void driveMotor(int which, int speed) {
  if (DRIVER_HAS_ENABLE) {
    if (which == 1) driveL298(L298_ENA, L298_IN1, L298_IN2, speed);
    else            driveL298(L298_ENB, L298_IN3, L298_IN4, speed);
  } else {
    if (which == 1) driveChannel(MOTOR1_PIN_A, MOTOR1_PIN_B, speed);
    else            driveChannel(MOTOR2_PIN_A, MOTOR2_PIN_B, speed);
  }
}

// The ONLY function the rest of the code uses for the motors. Positive = that wheel forward.
// Turning left (counter-clockwise, theta increasing) = left slower, right faster.
void setDrive(int left, int right) {
  if (INVERT_LEFT)  left  = -left;
  if (INVERT_RIGHT) right = -right;
  driveMotor(1, MOTOR1_IS_LEFT ? left : right);
  driveMotor(2, MOTOR1_IS_LEFT ? right : left);
}

void stopMotors() {
  setDrive(0, 0);
}

// Wrap an angle difference into -PI .. +PI (shortest way round).
float angleDifference(float target, float current) {
  float d = target - current;
  while (d > PI)  d -= 2 * PI;
  while (d < -PI) d += 2 * PI;
  return d;
}

// Read the vision system and return the PIVOT position (middle of the front
// axle) and heading. Returns false if the marker is not visible or the reading
// is the library's "not visible" value (-1, -1).
bool readPose(Pose &p) {
  if (!Enes100.isVisible()) return false;
  float mx = Enes100.getX();
  float my = Enes100.getY();
  p.theta = Enes100.getTheta();
  if (mx == -1.0f && my == -1.0f) return false;  // lost between calls
  p.x = mx + MARKER_TO_PIVOT * cos(p.theta);
  p.y = my + MARKER_TO_PIVOT * sin(p.theta);
  return true;
}

// Time limit for a leg of `dist` meters: 3x the time at top speed, plus 4 s.
unsigned long legTimeoutMs(float dist) {
  return 4000UL + (unsigned long)(3000.0f * fabs(dist) / TOP_SPEED_MPS);
}

// Wait (bounded) for a valid pose. Motors are stopped while waiting.
bool waitForPose(Pose &p, unsigned long timeoutMs) {
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (readPose(p)) return true;
    stopMotors();
    delay(LOOP_MS);
  }
  return false;
}

// Wait until the marker is visible, however long it takes. Motors stay stopped.
// Used where guessing would be dangerous (e.g. deciding which way to start).
void waitForPoseForever(Pose &p) {
  unsigned long lastMsg = millis();
  while (!readPose(p)) {
    stopMotors();
    if (millis() - lastMsg > 3000) {
      Serial.println(F("  waiting for marker to be visible..."));
      lastMsg = millis();
    }
    delay(LOOP_MS);
  }
}

// One ultrasonic reading in meters. Returns -1 if there was no echo (nothing within ~4 m).
float readDistanceOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (duration == 0) return -1.0;
  return duration * 0.000343f / 2.0f;  // speed of sound 343 m/s, there and back
}

// Median of 5 readings (ignores single bad echoes). -1 if most readings had no echo.
float readDistanceMedian() {
  float r[5];
  for (int i = 0; i < 5; i++) {
    float d = readDistanceOnce();
    r[i] = (d < 0) ? 99.0f : d;   // treat "no echo" as very far for sorting
    delay(30);
  }
  for (int i = 1; i < 5; i++) {   // insertion sort
    float v = r[i];
    int j = i - 1;
    while (j >= 0 && r[j] > v) { r[j + 1] = r[j]; j--; }
    r[j + 1] = v;
  }
  return (r[2] >= 99.0f) ? -1.0f : r[2];
}

// ============================================================================
//                              MOVEMENT PRIMITIVES
// ============================================================================

// Turn in place to face `target` (radians). Takes the shorter way round,
// slows down near the target, and confirms after stopping.
bool turnTo(float target) {
  unsigned long start = millis();
  Pose p;
  while (millis() - start < TURN_TIMEOUT_MS) {
    if (!readPose(p)) {            // marker lost: stop and wait
      stopMotors();
      delay(LOOP_MS);
      continue;
    }
    float err = angleDifference(target, p.theta);
    if (fabs(err) < TURN_TOL) {
      stopMotors();
      delay(250);                  // let it settle and let the vision data catch up
      if (readPose(p) && fabs(angleDifference(target, p.theta)) < TURN_TOL) {
        return true;
      }
      continue;                    // drifted out: correct again (gently, since err is small)
    }
    int pwm = constrain((int)(fabs(err) * TURN_KP), MIN_TURN_PWM, MAX_TURN_PWM);
    if (err > 0) setDrive(-pwm, pwm);   // turn left (CCW)
    else         setDrive(pwm, -pwm);   // turn right (CW)
    delay(LOOP_MS);
  }
  stopMotors();
  Serial.println(F("  turnTo: TIMEOUT"));
  return false;
}

// Drive a straight leg parallel to an axis.
//   alongX = true : drive in x to `target`, holding y = `hold`
//   alongX = false: drive in y to `target`, holding x = `hold`
//   stopRange > 0 : also stop when the ultrasonic sees something closer than this
//                   (2 readings in a row). Returns LEG_RANGE in that case.
//   maxPwm        : top speed for this leg.
int driveLeg(bool alongX, float target, float hold, float stopRange, int maxPwm) {
  Pose p;
  if (!waitForPose(p, 3000)) {
    Serial.println(F("  driveLeg: no vision"));
    return LEG_TIMEOUT;
  }

  float along = alongX ? p.x : p.y;
  if (fabs(target - along) <= POS_TOL) return LEG_ARRIVED;  // already there

  int dir = (target > along) ? 1 : -1;
  float legHeading = alongX ? (dir > 0 ? 0.0f : PI) : (dir > 0 ? HALF_PI : -HALF_PI);
  turnTo(legHeading);

  unsigned long timeout = legTimeoutMs(target - along);
  unsigned long start = millis();
  unsigned long lastSeen = millis();
  int closeCount = 0;

  while (millis() - start < timeout) {
    if (!readPose(p)) {
      // Marker lost (e.g. under the limbo rod): keep going briefly, then stop and wait.
      if (millis() - lastSeen > LOST_GRACE_MS) stopMotors();
      delay(LOOP_MS);
      continue;
    }
    lastSeen = millis();

    along = alongX ? p.x : p.y;
    float remaining = (target - along) * dir;
    if (remaining <= POS_TOL) {
      stopMotors();
      return LEG_ARRIVED;
    }

    if (stopRange > 0) {
      float d = readDistanceOnce();
      closeCount = (d > 0 && d < stopRange) ? closeCount + 1 : 0;
      if (closeCount >= 2) {
        stopMotors();
        return LEG_RANGE;
      }
    }

    // Sideways drift: how far the robot is to the RIGHT of the line, measured
    // so that a positive value means "steer left".
    float leftErr = alongX ? (hold - p.y) * cos(legHeading)
                           : -(hold - p.x) * sin(legHeading);
    float corr = constrain(CROSS_TRACK_K * leftErr, -MAX_CROSS_CORR, MAX_CROSS_CORR);
    float headingErr = angleDifference(legHeading + corr, p.theta);

    if (fabs(headingErr) > REALIGN_ERR) {   // knocked badly off course: stop and re-aim
      stopMotors();
      turnTo(legHeading + corr);
      continue;
    }

    int base  = constrain((int)(DRIVE_SLOWDOWN_KP * remaining), min(MIN_DRIVE_PWM, maxPwm), maxPwm);
    int steer = (int)(HEADING_KP * headingErr);
    setDrive(base - steer, base + steer);
    delay(LOOP_MS);
  }
  stopMotors();
  Serial.println(F("  driveLeg: TIMEOUT"));
  return LEG_TIMEOUT;
}

// Reverse in a straight line (keeping the current heading) for `dist` meters.
bool backUp(float dist) {
  Pose p0, p;
  if (!waitForPose(p0, 3000)) return false;
  float heading = p0.theta;
  unsigned long timeout = legTimeoutMs(dist);
  unsigned long start = millis();
  unsigned long lastSeen = millis();
  while (millis() - start < timeout) {
    if (!readPose(p)) {
      if (millis() - lastSeen > LOST_GRACE_MS) stopMotors();
      delay(LOOP_MS);
      continue;
    }
    lastSeen = millis();
    float moved = sqrt(sq(p.x - p0.x) + sq(p.y - p0.y));
    if (moved >= dist) break;
    // Turning rate depends on (right - left), the same whether driving forward or backward.
    int steer = (int)(HEADING_KP * angleDifference(heading, p.theta));
    setDrive(-BACKUP_PWM - steer, -BACKUP_PWM + steer);
    delay(LOOP_MS);
  }
  stopMotors();
  return true;
}

// ============================================================================
//                              MISSION STEPS
// ============================================================================

// Scan x for a column: where the pivot must be so the sensor is SCAN_STANDOFF
// from the near face of that column's obstacles.
float scanX(int col) {
  return COL_X[col] - OBST_HALF_W - SCAN_STANDOFF - PIVOT_TO_SENSOR;
}

// Farthest any part of the robot reaches from the pivot while turning in place
// (the rear corners).
float swingRadius() {
  return sqrt(sq(PIVOT_TO_BACK) + sq(HALF_WIDTH));
}

// Step 2-3: drive to the pylon and dock with the hook over its center.
void goToPylon() {
  Pose p;
  waitForPoseForever(p);           // must be a real reading: it decides which way to go
  bool startTop = (p.y > 1.0);
  float siteY   = startTop ? SITE_Y_BOTTOM : SITE_Y_TOP;
  float side    = startTop ? 1.0f : -1.0f;  // approach from the start side

  Serial.print(F("Start: "));
  Serial.println(startTop ? F("TOP (A), pylon at bottom (B)") : F("BOTTOM (B), pylon at top (A)"));

  // 1) Vision: drive to a point where the sensor is PREDOCK_GAP from the
  //    pylon's nominal position, lined up with it in x.
  float preY = siteY + side * (PYLON_RADIUS + PREDOCK_GAP + PIVOT_TO_SENSOR);
  driveLeg(false, preY, SITE_X, 0, MAX_DRIVE_PWM);

  // 2) Ultrasonic: the pylon can be up to 5 cm from its nominal spot, so
  //    measure where it really is (only trust a reading near what we expect).
  float pylonY = siteY;
  waitForPoseForever(p);
  float d = readDistanceMedian();
  if (d > PREDOCK_GAP - 0.08 && d < PREDOCK_GAP + 0.08) {
    // Sensor face -> pylon center along the robot's axis. An off-center sensor
    // hits the curved side, which is closer to the center than R.
    float s2 = sq(PYLON_RADIUS) - sq(SENSOR_SIDE_OFFSET);
    float faceToCenter = (s2 > 0) ? sqrt(s2) : 0.0f;
    pylonY = p.y - side * (PIVOT_TO_SENSOR + d + faceToCenter);
    Serial.print(F("  pylon measured at y=")); Serial.println(pylonY, 3);
  } else {
    Serial.print(F("  ultrasonic reading ")); Serial.print(d, 3);
    Serial.println(F(" not plausible: using nominal pylon position"));
  }

  // 3) Creep in (vision) until the hook is over the pylon center.
  //    The sensor is too close or too far off-center to help at this range.
  float dockY = pylonY + side * PIVOT_TO_HOOK;
  driveLeg(false, dockY, SITE_X, 0, CREEP_PWM);

  if (waitForPose(p, 2000)) {
    float hookX = p.x + PIVOT_TO_HOOK * cos(p.theta);
    float hookY = p.y + PIVOT_TO_HOOK * sin(p.theta);
    Serial.print(F("Docked. Hook est. ("));
    Serial.print(hookX, 3); Serial.print(F(", ")); Serial.print(hookY, 3);
    Serial.print(F("), pylon est. ("));
    Serial.print(SITE_X, 3); Serial.print(F(", ")); Serial.print(pylonY, 3);
    Serial.println(F(")"));
  }
}

// Step 4: placeholder for the Data Extraction tasks.
void doMission() {
  Serial.println(F("doMission(): placeholder"));
  // TODO: measure duty cycle, extract puck, test magnetism.
  // Send each FINAL value once (rules: no running stream of messages), e.g.:
  //   Enes100.mission(CYCLE, dutyCyclePercent);
  //   Enes100.mission(MAGNETISM, isMagnetic ? MAGNETIC : NOT_MAGNETIC);
  delay(1000);
}

// At a column's scan point, check the first `n` rows of `order` until one is
// clear. Leaves the robot at (scanX, chosen row) facing +x. Sets rowBlocked[r]
// for every row it found blocked. Returns the chosen row index.
int chooseRow(int col, const int order[3], int n, bool rowBlocked[3]) {
  float sx = scanX(col);
  float bestReading = -2.0;
  int bestRow = order[0];

  for (int k = 0; k < n; k++) {
    int row = order[k];
    driveLeg(false, ROW_Y[row], sx, 0, MAX_DRIVE_PWM);   // slide (in y) to this row
    turnTo(0);                             // face the column

    Pose p;
    waitForPoseForever(p);
    float reading = readDistanceMedian();
    float expectedFace = (COL_X[col] - OBST_HALF_W) - (p.x + PIVOT_TO_SENSOR);
    bool clear = (reading < 0) || (reading > expectedFace + ROW_CLEAR_MARGIN);

    Serial.print(F("  col ")); Serial.print(col + 1);
    Serial.print(F(" row y=")); Serial.print(ROW_Y[row], 2);
    Serial.print(F(" reading=")); Serial.print(reading, 2);
    Serial.print(F(" expected face=")); Serial.print(expectedFace, 2);
    Serial.println(clear ? F(" -> CLEAR") : F(" -> blocked"));

    rowBlocked[row] = !clear;
    if (clear) return row;

    float score = (reading < 0) ? 99.0f : reading;
    if (score > bestReading) { bestReading = score; bestRow = row; }
  }
  // Every row looked blocked: one of them is probably the (low, traversable)
  // rumble strip. Take the row with the farthest reading.
  Serial.println(F("  all rows look blocked: taking the farthest reading (likely rumbles)"));
  driveLeg(false, ROW_Y[bestRow], sx, 0, MAX_DRIVE_PWM);
  turnTo(0);
  return bestRow;
}

// Sort row indices by distance from y (nearest first), optionally putting
// "preferFirst" rows ahead of the others.
void rowOrder(float y, const bool preferFirst[3], int out[3]) {
  int n = 0;
  for (int pass = 0; pass < 2; pass++) {
    bool wantPreferred = (pass == 0);
    int idx[3]; int m = 0;
    for (int r = 0; r < 3; r++) {
      if (preferFirst[r] == wantPreferred) idx[m++] = r;
    }
    for (int i = 1; i < m; i++) {        // sort by |ROW_Y - y|
      int v = idx[i]; int j = i - 1;
      while (j >= 0 && fabs(ROW_Y[idx[j]] - y) > fabs(ROW_Y[v] - y)) { idx[j + 1] = idx[j]; j--; }
      idx[j + 1] = v;
    }
    for (int i = 0; i < m; i++) out[n++] = idx[i];
  }
}

// Step 5: get through both obstacle columns.
void passObstacles() {
  Pose p;
  waitForPoseForever(p);

  // Drive (in x) to the first scan point at the current height.
  driveLeg(true, scanX(0), p.y, SAFETY_STOP, MAX_DRIVE_PWM);

  bool blockedCol1[3] = {false, false, false};
  bool none[3] = {false, false, false};
  int col1Row = -1;  // row used to pass column 1

  for (int col = 0; col < 2; col++) {
    float nextX = (col == 0) ? scanX(1) : OPEN_X;
    bool blocked[3] = {false, false, false};

    for (int attempt = 0; attempt < 3; attempt++) {
      waitForPoseForever(p);
      int order[3];
      if (col == 0) {
        rowOrder(p.y, none, order);
      } else {
        // Rows blocked at column 1 should be clear at column 2: try them first.
        // The row we passed column 1 in must hold a column-2 obstacle: try it last.
        rowOrder(p.y, blockedCol1, order);
        for (int i = 0; i < 2; i++) {
          if (order[i] == col1Row) { int t = order[i]; order[i] = order[i + 1]; order[i + 1] = t; }
        }
      }
      // Skip rows already found blocked on an earlier attempt.
      int filtered[3]; int m = 0;
      for (int i = 0; i < 3; i++) if (!blocked[order[i]]) filtered[m++] = order[i];
      if (m == 0) {                       // everything marked blocked: start over
        for (int i = 0; i < 3; i++) { filtered[i] = order[i]; blocked[i] = false; }
        m = 3;
      }

      bool foundBlocked[3] = {false, false, false};
      int row = chooseRow(col, filtered, m, foundBlocked);
      for (int r = 0; r < 3; r++) {
        if (foundBlocked[r]) {
          blocked[r] = true;
          if (col == 0) blockedCol1[r] = true;
        }
      }

      if (col == 0) col1Row = row;

      Serial.print(F("Column ")); Serial.print(col + 1);
      Serial.print(F(": passing in row y=")); Serial.println(ROW_Y[row], 2);

      int res = driveLeg(true, nextX, ROW_Y[row], SAFETY_STOP, MAX_DRIVE_PWM);
      if (res != LEG_RANGE) break;  // got past (or timed out: carry on anyway)

      // Something unexpected in front: mark this row blocked, back up to the scan point, try again.
      Serial.println(F("  unexpected obstacle: backing up and trying another row"));
      blocked[row] = true;
      if (col == 0) blockedCol1[row] = true;
      waitForPoseForever(p);
      backUp(max(0.0f, p.x - scanX(col)));
    }
  }
}

// Final leg: cross the limbo/log line and stop inside the goal zone.
// Different from driveLeg on purpose:
//   - steady CROSSING_PWM, no slow-down (needs full torque to climb the log, and
//     must not crawl under the limbo where the rod can hide the marker),
//   - if the marker is lost, keep going straight instead of stopping
//     (nothing ahead but the goal zone), but give up after CROSS_LOST_MAX_MS
//     so it can't drive into the x = 4.0 wall,
//   - no ultrasonic stop (the log / limbo walls would trigger it).
void crossToGoal(float laneY) {
  turnTo(0);
  Pose p;
  waitForPoseForever(p);
  unsigned long timeout = legTimeoutMs(GOAL_X - p.x);
  unsigned long start = millis();
  unsigned long lastSeen = millis();
  while (millis() - start < timeout) {
    if (!readPose(p)) {
      if (millis() - lastSeen > CROSS_LOST_MAX_MS) {
        Serial.println(F("  crossing: marker lost too long, stopping"));
        break;
      }
      setDrive(CROSSING_PWM, CROSSING_PWM);   // straight ahead, no steering on stale data
      delay(LOOP_MS);
      continue;
    }
    lastSeen = millis();
    if (p.x >= GOAL_X) break;

    float corr = constrain(CROSS_TRACK_K * (laneY - p.y), -MAX_CROSS_CORR, MAX_CROSS_CORR);
    int steer = (int)(HEADING_KP * angleDifference(corr, p.theta));
    setDrive(CROSSING_PWM - steer, CROSSING_PWM + steer);
    delay(LOOP_MS);
  }
  stopMotors();
}

// Steps 6-7: change into the limbo/log lane, then drive into the goal zone.
void goToGoal() {
  float laneY = USE_LIMBO ? LIMBO_LANE_Y : LOG_LANE_Y;
  Pose p;
  waitForPoseForever(p);

  driveLeg(true, OPEN_X, p.y, 0, MAX_DRIVE_PWM);    // make sure we're in the open zone
  driveLeg(false, laneY, OPEN_X, 0, MAX_DRIVE_PWM); // slide into the lane
  crossToGoal(laneY);

  if (waitForPose(p, 3000)) {
    Serial.print(F("Final position: x="));
    Serial.print(p.x, 3);
    Serial.print(F(" y="));
    Serial.print(p.y, 3);
    Serial.print(F("  rear edge est x="));
    Serial.print(p.x - PIVOT_TO_BACK, 3);
    Serial.println(F(" (needs > 3.40)"));
  }
}

// Prints the key positions and checks the robot fits. A "WARNING" means a
// dimension or setting needs changing before running.
void printCheck(const __FlashStringHelper* what, float value, bool ok) {
  Serial.print(what);
  Serial.print(value, 3);
  Serial.println(ok ? F("  ok") : F("  <-- WARNING"));
}

void printPlan() {
  float swing = swingRadius();
  Serial.println(F("---- Plan (pivot positions, meters) ----"));
  Serial.print(F("Swing radius when turning: ")); Serial.println(swing, 3);
  Serial.print(F("Column 1 scan x = ")); Serial.println(scanX(0), 3);
  Serial.print(F("Column 2 scan x = ")); Serial.println(scanX(1), 3);
  printCheck(F("  rear swing clearance from column 1 obstacles (need > 0.02): "),
             scanX(1) - swing - (COL_X[0] + OBST_HALF_W),
             scanX(1) - swing - (COL_X[0] + OBST_HALF_W) > 0.02);
  printCheck(F("  rear swing clearance from column 2 at open zone (need > 0.02): "),
             OPEN_X - swing - (COL_X[1] + OBST_HALF_W),
             OPEN_X - swing - (COL_X[1] + OBST_HALF_W) > 0.02);
  Serial.print(F("Lane: ")); Serial.println(USE_LIMBO ? F("LIMBO y=1.5") : F("LOG y=0.5"));
  Serial.print(F("Goal x = ")); Serial.println(GOAL_X, 3);
  printCheck(F("  hook tip to far wall at goal (need > 0.03): "),
             4.0f - (GOAL_X + PIVOT_TO_HOOK), 4.0f - (GOAL_X + PIVOT_TO_HOOK) > 0.03);
  if (DRIVER_HAS_ENABLE && L298_ENB == 8) {
    Serial.println(F("WARNING: L298 ENB on D8 is not a PWM pin on the UNO R4 (see config)."));
  }
}

// ============================================================================
//                              BENCH TEST MODE
// ============================================================================
// Put the robot on blocks (wheels off the ground) or on the floor with room.
void benchTest() {
  Serial.println(F("\n==== BENCH TEST ===="));
  Serial.println(F("1) BOTH wheels FORWARD for 1.5 s"));
  setDrive(160, 160); delay(1500); stopMotors(); delay(1500);

  Serial.println(F("2) LEFT wheel only, FORWARD for 1.5 s"));
  Serial.println(F("   Wrong wheel (right one moved)? -> flip MOTOR1_IS_LEFT, re-upload, and"));
  Serial.println(F("   run this test again BEFORE judging direction."));
  Serial.println(F("   Correct wheel but went backward? -> flip INVERT_LEFT"));
  setDrive(160, 0); delay(1500); stopMotors(); delay(1500);

  Serial.println(F("3) RIGHT wheel only, FORWARD for 1.5 s"));
  Serial.println(F("   Went backward? -> flip INVERT_RIGHT"));
  setDrive(0, 160); delay(1500); stopMotors(); delay(1500);

  Serial.println(F("4) Turn LEFT (counter-clockwise seen from above) for 1 s"));
  setDrive(-160, 160); delay(1000); stopMotors(); delay(1500);

  Serial.println(F("5) Ultrasonic: 20 readings (move your hand in front)"));
  for (int i = 0; i < 20; i++) {
    Serial.print(F("   distance (m): "));
    Serial.println(readDistanceMedian(), 3);
    delay(200);
  }
  Serial.println(F("==== done. Set BENCH_TEST to 0 when everything is right. ===="));
}

// ============================================================================
//                                SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(9600);

  if (DRIVER_HAS_ENABLE) {
    int pins[6] = {L298_ENA, L298_IN1, L298_IN2, L298_ENB, L298_IN3, L298_IN4};
    for (int i = 0; i < 6; i++) pinMode(pins[i], OUTPUT);
  } else {
    pinMode(MOTOR1_PIN_A, OUTPUT);
    pinMode(MOTOR1_PIN_B, OUTPUT);
    pinMode(MOTOR2_PIN_A, OUTPUT);
    pinMode(MOTOR2_PIN_B, OUTPUT);
  }
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  stopMotors();
  delay(1000);

#if BENCH_TEST
  benchTest();
#else
  printPlan();
  Serial.println(F("Connecting to vision system..."));
  Enes100.begin(TEAM_NAME, DATA, MARKER_ID, ROOM_NUM);

  // Wait (motors stopped) until connected AND the marker is seen.
  unsigned long lastMsg = millis();
  while (!(Enes100.isConnected() && Enes100.isVisible())) {
    if (millis() - lastMsg > 3000) {
      Serial.print(F("  waiting: connected="));
      Serial.print(Enes100.isConnected() ? F("yes") : F("no"));
      Serial.print(F(" visible="));
      Serial.println(Enes100.isVisible() ? F("yes") : F("no"));
      lastMsg = millis();
    }
    delay(250);
  }
  Serial.println(F("Vision OK."));
  visionReady = true;
#endif
}

void loop() {
#if !BENCH_TEST
  static bool done = false;
  if (!done && visionReady) {
    done = true;
    unsigned long missionStart = millis();

    Serial.println(F("== Step 1: go to pylon =="));
    goToPylon();

    Serial.println(F("== Step 2: mission =="));
    doMission();
    backUp(0.15);

    Serial.println(F("== Step 3: obstacles =="));
    passObstacles();

    Serial.println(F("== Step 4: goal =="));
    goToGoal();

    Serial.print(F("== DONE in "));
    Serial.print((millis() - missionStart) / 1000);
    Serial.println(F(" s (limit 300 s) =="));
  }
#endif
  stopMotors();
  delay(100);
}
