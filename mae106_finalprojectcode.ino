#include <Servo.h>
#include <Wire.h>
#include <LIS3MDL.h>
#include <LSM6.h>

// ============================================================
// PIN DEFINITIONS
// ============================================================
const int PIN_PISTON       = 2;
const int PIN_LIMIT_SWITCH = 4;
const int PIN_SERVO        = 3;

// ============================================================
// WHEEL GEOMETRY & PHYSICAL CONVERSION
// ============================================================
const float WHEEL_DIAMETER_MM = 69.0;
const float DISTANCE_PER_TICK = (PI * WHEEL_DIAMETER_MM) / 1000.0;

// ============================================================
// TUNING PARAMETERS
// ============================================================
const float METERS_BEFORE_TURN = 0.90;
const float TURN_DEGREES       = 90.0;
const float HEADING_DEADBAND   = 3.0;

const float Kp               = 3.2;
const float Ki               = 0.07;
const float KI_WINDUP_LIMIT  = 30.0;

// ============================================================
// SERVO GEOMETRY
// ============================================================
const int SERVO_CENTER    = 90;
const int SERVO_LEFT_MAX  = 105;
const int SERVO_RIGHT_MAX = 75;

// ============================================================
// PISTON / HOPPER TIMING
// ============================================================
const unsigned long PISTON_ON_MS  = 320;
const unsigned long PISTON_OFF_MS = 850;

// ============================================================
// [FILTER] NOISE SUPPRESSION PARAMETERS — tune if needed
// ============================================================
const unsigned long MAG_BLANK_MS = 250;   // How long to hold last-good heading after a solenoid fire
                                          // 60 ms covers the main inductive transient; raise to 80–100
                                          // if you still see spikes on the Serial plotter.
const int MEDIAN_WINDOW = 7;              // Must be odd. 5 = good balance of lag vs. smoothing.
                                          // Raise to 7 only if spikes persist; it adds ~1 extra loop of lag.

// ============================================================
// POLOLU SENSOR OBJECTS & CALIBRATION VALUES
// ============================================================
LIS3MDL mag;
LSM6 imu;

LIS3MDL::vector<int16_t> m_min = {-1617, -7425, +3280};
LIS3MDL::vector<int16_t> m_max = {+1502, -4534, +4254};

// ============================================================
// ROBOT STATE MACHINE
// ============================================================
enum RobotState { STRAIGHT, TURNING, HOLD };
RobotState robotState = STRAIGHT;

// ============================================================
// GLOBAL VARIABLES
// ============================================================
Servo steeringServo;

int  tickCount       = 0;
byte lastSwitchState = HIGH;

bool pistonFiring        = false;
unsigned long lastPistonTime = 0;

float baselineHeading = 0.0;
float targetHeading   = 0.0;
float integralError   = 0.0;
unsigned long lastLoopTime = 0;

unsigned long lastSerialPrint     = 0;
const unsigned long SERIAL_INTERVAL_MS = 200;

// [FILTER] Blanking window state
unsigned long blankUntilMs = 0;      // millis() timestamp after which readings are trusted again
float         lastGoodHeading = 0.0; // Last non-blanked, non-filtered heading (fed into median)

// [FILTER] Median filter circular buffer
float  medBuf[MEDIAN_WINDOW];        // Raw (but non-blanked) heading samples
int    medIdx    = 0;                // Next write position
int    medCount  = 0;                // How many valid samples are in the buffer (0 → MEDIAN_WINDOW)
float  medSorted[MEDIAN_WINDOW];     // Scratch space for insertion sort — avoids heap allocation

// Forward declarations
float getCalibratedHeading();
float getFilteredHeading();          // [FILTER] New public entry point for the rest of the code
float computeHeadingInternal(LIS3MDL::vector<int> from);
void  managePiston();
void  printTelemetry(float heading, float distance);
float wrapAngle(float a);
float wrapAngle360(float a);
float medianOfBuffer();              // [FILTER] Median helper

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(9600);
  delay(17000);

  pinMode(PIN_PISTON, OUTPUT);
  digitalWrite(PIN_PISTON, LOW);

  steeringServo.attach(PIN_SERVO);
  steeringServo.write(SERVO_CENTER);

  pinMode(PIN_LIMIT_SWITCH, INPUT_PULLUP);

  Wire.begin();
  Serial.println("=== MAE 106 Robot Initializing ===");

  if (!mag.init()) { Serial.println("Error: LIS3MDL not found!"); while (1); }
  mag.enableDefault();

  if (!imu.init()) { Serial.println("Error: LSM6 not found!"); while (1); }
  imu.enableDefault();

  // [FILTER] Pre-fill the median buffer so the robot starts with a stable heading estimate
  //          rather than using whatever garbage was in RAM.
  delay(200);
  for (int i = 0; i < MEDIAN_WINDOW; i++) {
    mag.read();
    imu.read();
    medBuf[i] = getCalibratedHeading();
    delay(10);
  }
  medCount = MEDIAN_WINDOW;
  medIdx   = 0;

  baselineHeading = getFilteredHeading(); // Use the filtered value as our locked-in reference
  targetHeading   = wrapAngle360(baselineHeading + TURN_DEGREES);

  Serial.print("Baseline heading: "); Serial.print(baselineHeading); Serial.println(" deg");
  Serial.print("Target heading:   "); Serial.print(targetHeading);   Serial.println(" deg");
  Serial.println("State: STRAIGHT");
  Serial.println("---------------------------------");

  lastLoopTime = millis();
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  unsigned long now = millis();
  float dt = (now - lastLoopTime) / 1000.0;
  lastLoopTime = now;
  if (dt <= 0.0) dt = 0.001;

  managePiston();

  byte currentSwitchState = digitalRead(PIN_LIMIT_SWITCH);
  if (lastSwitchState == HIGH && currentSwitchState == LOW) tickCount++;
  lastSwitchState = currentSwitchState;

  mag.read();
  imu.read();

  // [FILTER] All heading consumers now call getFilteredHeading() — one clean number
  float currentHeading   = getFilteredHeading();
  float distanceTraveled = tickCount * DISTANCE_PER_TICK;

  if (now - lastSerialPrint >= SERIAL_INTERVAL_MS) {
    lastSerialPrint = now;
    printTelemetry(currentHeading, distanceTraveled);
  }

  switch (robotState) {

    case STRAIGHT: {
      float error   = wrapAngle(baselineHeading - currentHeading);
      integralError = constrain(integralError + error * dt, -KI_WINDUP_LIMIT, KI_WINDUP_LIMIT);
      int servoCmd  = constrain(SERVO_CENTER + (int)(Kp * error + Ki * integralError),
                                SERVO_LEFT_MAX, SERVO_RIGHT_MAX);
      steeringServo.write(servoCmd);
      if (distanceTraveled >= METERS_BEFORE_TURN) {
        integralError = 0.0;
        Serial.println(">> TURNING state entered");
        robotState = TURNING;
      }
      break;
    }

    case TURNING: {
      float error   = wrapAngle(targetHeading - currentHeading);
      integralError = constrain(integralError + error * dt, -KI_WINDUP_LIMIT, KI_WINDUP_LIMIT);
      int servoCmd  = constrain(SERVO_CENTER + (int)(Kp * error + Ki * integralError),
                                SERVO_LEFT_MAX, SERVO_RIGHT_MAX);
      steeringServo.write(servoCmd);
      if (abs(error) <= HEADING_DEADBAND) {
        integralError = 0.0;
        Serial.println(">> HOLD state entered — turn complete");
        robotState = HOLD;
      }
      break;
    }

    case HOLD: {
      float error   = wrapAngle(targetHeading - currentHeading);
      integralError = constrain(integralError + error * dt, -KI_WINDUP_LIMIT, KI_WINDUP_LIMIT);
      int servoCmd  = constrain(SERVO_CENTER + (int)(Kp * error + Ki * integralError),
                                SERVO_LEFT_MAX, SERVO_RIGHT_MAX);
      steeringServo.write(servoCmd);
      break;
    }
  }
}

// ============================================================
// [FILTER] BLANKING WINDOW + MEDIAN FILTER
// Call this instead of getCalibratedHeading() everywhere.
// ============================================================
float getFilteredHeading() {
  unsigned long now = millis();

  if (now < blankUntilMs) {
    // We are inside a blanking window — solenoid fired recently.
    // Return the last known-good median value without touching the buffer.
    return lastGoodHeading;
  }

  // Outside the blanking window: read the raw calibrated heading and push it into
  // the median buffer.
  float raw = getCalibratedHeading();

  medBuf[medIdx] = raw;
  medIdx = (medIdx + 1) % MEDIAN_WINDOW;
  if (medCount < MEDIAN_WINDOW) medCount++;

  lastGoodHeading = medianOfBuffer();
  return lastGoodHeading;
}

// ============================================================
// [FILTER] MEDIAN HELPER — insertion sort on a small fixed array.
// No dynamic allocation; safe for Arduino's tiny stack.
// ============================================================
float medianOfBuffer() {
  // Copy only the valid portion of the circular buffer into scratch space
  for (int i = 0; i < medCount; i++) medSorted[i] = medBuf[i];

  // Insertion sort (fast enough for MEDIAN_WINDOW ≤ 7)
  for (int i = 1; i < medCount; i++) {
    float key = medSorted[i];
    int   j   = i - 1;
    while (j >= 0 && medSorted[j] > key) {
      medSorted[j + 1] = medSorted[j];
      j--;
    }
    medSorted[j + 1] = key;
  }

  return medSorted[medCount / 2]; // Middle element
}

// ============================================================
// PISTON: flag the blanking window every time the solenoid fires
// ============================================================
void managePiston() {
  unsigned long now = millis();

  if (pistonFiring) {
    if (now - lastPistonTime >= PISTON_ON_MS) {
      digitalWrite(PIN_PISTON, LOW);
      pistonFiring   = false;
      lastPistonTime = now;
    }
  } else {
    if (now - lastPistonTime >= PISTON_OFF_MS) {
      digitalWrite(PIN_PISTON, HIGH);
      pistonFiring   = true;
      lastPistonTime = now;

      // [FILTER] Mark headings as potentially corrupted for the next MAG_BLANK_MS milliseconds.
      // blankUntilMs is set at the RISING edge (solenoid energizes) because that's when
      // the inductive current surge is largest. The falling edge (de-energize) also produces
      // a transient, so the blank window is intentionally longer than PISTON_ON_MS.
      blankUntilMs = now + MAG_BLANK_MS;
    }
  }
}

// ============================================================
// POLOLU TILT-COMPENSATED HEADING — unchanged from original
// ============================================================
float getCalibratedHeading() {
  return computeHeadingInternal((LIS3MDL::vector<int>){1, 0, 0});
}

float computeHeadingInternal(LIS3MDL::vector<int> from) {
  LIS3MDL::vector<int32_t> temp_m = {mag.m.x, mag.m.y, mag.m.z};
  LIS3MDL::vector<int16_t> a      = {imu.a.x, imu.a.y, imu.a.z};

  temp_m.x -= ((int32_t)m_min.x + m_max.x) / 2;
  temp_m.y -= ((int32_t)m_min.y + m_max.y) / 2;
  temp_m.z -= ((int32_t)m_min.z + m_max.z) / 2;

  LIS3MDL::vector<float> E, N;
  LIS3MDL::vector_cross(&temp_m, &a, &E);
  LIS3MDL::vector_normalize(&E);
  LIS3MDL::vector_cross(&a, &E, &N);
  LIS3MDL::vector_normalize(&N);

  float heading = atan2(LIS3MDL::vector_dot(&E, &from),
                        LIS3MDL::vector_dot(&N, &from)) * 180.0 / PI;
  if (heading < 0) heading += 360.0;
  return heading;
}

// ============================================================
// TELEMETRY & ANGLE HELPERS — unchanged
// ============================================================
void printTelemetry(float heading, float distance) {
  const char* stateLabel;
  switch (robotState) {
    case STRAIGHT: stateLabel = "STRAIGHT"; break;
    case TURNING:  stateLabel = "TURNING";  break;
    case HOLD:     stateLabel = "HOLD";     break;
    default:       stateLabel = "UNKNOWN";
  }
  Serial.print("State: ");      Serial.print(stateLabel);
  Serial.print(" | Hdg: ");     Serial.print(heading, 1);         Serial.print(" deg");
  Serial.print(" | Target: ");  Serial.print(targetHeading, 1);   Serial.print(" deg");
  Serial.print(" | Dist: ");    Serial.print(distance, 2);        Serial.print(" / ");
  Serial.print(METERS_BEFORE_TURN, 2); Serial.println(" m");
}

float wrapAngle(float a) {
  while (a >  180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

float wrapAngle360(float a) {
  while (a >= 360.0) a -= 360.0;
  while (a <    0.0) a += 360.0;
  return a;
}