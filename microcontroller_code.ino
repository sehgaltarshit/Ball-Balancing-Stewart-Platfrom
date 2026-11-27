
 // ==========================================================
 // THREE-MOTOR BALL BALANCING ROBOT
 // Direct GPIO control - NO AccelStepper library
 // ==========================================================

// ==========================================================
// PINS (STEP / DIR for three DRV8825 drivers)
// ==========================================================
const int STEP_PIN[3] = {8, 5, 2};
const int DIR_PIN[3]  = {9, 6, 3};
const int EN_PIN = 4;

// 200 steps/rev * 16 microstepping
const float STEPS_PER_REV = 200.0 * 16;

const int MOTOR_SIGN[3] = {-1, -1, -1};

// ==========================================================
// MOTOR CONTROL SETTINGS
// ==========================================================
const float MAX_SPEED_STEPS = 4000;
const float ACCEL_STEPS = 20000;

const float RAISE_SPEED_STEPS = 1000;
const float RAISE_ACCEL_STEPS = 2000;

// Motor state variables
long motorPosition[3] = {0, 0, 0};
long motorTarget[3] = {0, 0, 0};

float motorSpeed[3] = {0, 0, 0};

unsigned long lastStepUs[3] = {0, 0, 0};
unsigned long lastUpdateUs[3] = {0, 0, 0};
unsigned long pulseStartUs[3] = {0, 0, 0};

bool pulseHigh[3] = {false, false, false};

float currentMaxSpeed = RAISE_SPEED_STEPS;
float currentAcceleration = RAISE_ACCEL_STEPS;

const unsigned long STEP_PULSE_US = 3;
const unsigned long DIR_SETUP_US = 5;

// ==========================================================
// BALL POSITION (pixels -> length units)
// ==========================================================
float scalingFac = 0.066;

float x = 0, y = 0;
float x_ref = 319 * scalingFac;
float y_ref = 239 * scalingFac;

float xPrev = 0, yPrev = 0;
float vx = 0, vy = 0;

unsigned long lastUs = 0;

const float VEL_FILTER = 0.3;

// ==========================================================
// CONTROLLER (PD)
// ==========================================================
const float Kp = 1.5;
const float Kd = 0.8*2;

const float MAX_TILT_DEG = 10.0;

const float SIGN_X = 1.0;
const float SIGN_Y = 1.0;

// ==========================================================
// PLATFORM GEOMETRY
// ==========================================================
const float La = 85.0;
const float Lc = 159.3;
const float rb = 60.0;

const float LEVEL_ANGLE_DEG = 30.0;
float R0 = 0;

const float psi[3] = {0.0, 120.0, 240.0};

float xp[3], yp[3];

const float THETA_MIN = -15.0;
const float THETA_MAX = 60.0;
const float THETA_HOME = -12.0;

// ==========================================================
// STATE / COMMUNICATION
// ==========================================================
enum State { RAISING, SETTLING, RUNNING };

State state = RAISING;

unsigned long settleStartMs = 0;
const unsigned long SETTLE_MS = 1500;

String rxBuf = "";

bool ballVisible = false;

unsigned long lastPacketMs = 0;
const unsigned long TIMEOUT_MS = 500;

const bool DEBUG = false;
unsigned long lastDebugMs = 0;

// ==========================================================
// HELPERS
// ==========================================================
long degreesToSteps(float degrees) {
  return lround(degrees * STEPS_PER_REV / 360.0);
}

// Set current motor speed and acceleration limits
void setMotorLimits(float speed, float acceleration) {
  currentMaxSpeed = speed;
  currentAcceleration = acceleration;
}

// Check whether all motors have reached their targets
bool allMotorsAtTarget() {
  for (int i = 0; i < 3; i++) {
    if (motorPosition[i] != motorTarget[i]) {
      return false;
    }
  }

  return true;
}

// ==========================================================
// NON-BLOCKING STEPPER ENGINE
// ==========================================================
void updateMotor(int i) {

  unsigned long now = micros();

  // Finish the STEP pulse
  if (pulseHigh[i]) {
    if ((unsigned long)(now - pulseStartUs[i]) >= STEP_PULSE_US) {
      digitalWrite(STEP_PIN[i], LOW);
      pulseHigh[i] = false;
    }
  }

  // Time since previous update
  float dt = (now - lastUpdateUs[i]) * 0.000001;
  lastUpdateUs[i] = now;

  if (dt > 0.05) dt = 0.05;

  long remaining = motorTarget[i] - motorPosition[i];

  // Motor has reached its target
  if (remaining == 0) {
    motorSpeed[i] = 0;
    return;
  }

  // Calculate direction
  int direction = (remaining > 0) ? 1 : -1;

  // Calculate stopping speed based on remaining distance
  float distance = labs(remaining);

  float desiredSpeed = sqrt(
    2.0 * currentAcceleration * distance
  );

  if (desiredSpeed > currentMaxSpeed) {
    desiredSpeed = currentMaxSpeed;
  }

  // Accelerate or decelerate
  if (motorSpeed[i] < desiredSpeed) {
    motorSpeed[i] += currentAcceleration * dt;

    if (motorSpeed[i] > desiredSpeed) {
      motorSpeed[i] = desiredSpeed;
    }
  }
  else if (motorSpeed[i] > desiredSpeed) {
    motorSpeed[i] -= currentAcceleration * dt;

    if (motorSpeed[i] < desiredSpeed) {
      motorSpeed[i] = desiredSpeed;
    }
  }

  if (motorSpeed[i] < 1.0) return;

  // Wait until the previous STEP pulse is finished
  if (pulseHigh[i]) return;

  // Calculate time between steps
  unsigned long stepInterval = (unsigned long)(
    1000000.0 / motorSpeed[i]
  );

  if ((unsigned long)(now - lastStepUs[i]) < stepInterval) {
    return;
  }

  // Set motor direction
  digitalWrite(DIR_PIN[i], direction > 0 ? HIGH : LOW);

  // Allow DIR signal to settle before STEP pulse
  delayMicroseconds(DIR_SETUP_US);

  // Generate STEP pulse
  digitalWrite(STEP_PIN[i], HIGH);

  pulseHigh[i] = true;
  pulseStartUs[i] = micros();
  lastStepUs[i] = pulseStartUs[i];

  // Update motor position
  motorPosition[i] += direction;
}

// Update all three motors
void runMotors() {
  for (int i = 0; i < 3; i++) {
    updateMotor(i);
  }
}

// ==========================================================
// SERIAL COMMUNICATION
// ==========================================================
bool receiveCoordinates(float &px, float &py) {

  bool got = false;

  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\n') {

      int comma = rxBuf.indexOf(',');

      if (comma > 0) {
        px = rxBuf.substring(0, comma).toFloat();
        py = rxBuf.substring(comma + 1).toFloat();

        got = true;
      }

      rxBuf = "";

    } else if (c != '\r' && rxBuf.length() < 32) {

      rxBuf += c;
    }
  }

  return got;
}

// ==========================================================
// INVERSE KINEMATICS
// ==========================================================
void setPlatformTilt(float alphaDeg, float betaDeg) {

  float alpha = alphaDeg * DEG_TO_RAD;
  float beta = betaDeg * DEG_TO_RAD;

  for (int i = 0; i < 3; i++) {

    float zi = yp[i] * alpha - xp[i] * beta + R0;

    float A = zi * zi + La * La - Lc * Lc;
    float B = 2.0 * zi * La;

    float ratio = constrain(A / B, -1.0, 1.0);

    float thetaDeg = asin(ratio) * RAD_TO_DEG;

    thetaDeg = constrain(
      thetaDeg,
      THETA_MIN,
      THETA_MAX
    );

    motorTarget[i] =
      MOTOR_SIGN[i] * degreesToSteps(thetaDeg);
  }
}

// ==========================================================
// LEVEL PLATFORM
// ==========================================================
void levelPlatform() {

  vx = 0;
  vy = 0;

  setPlatformTilt(0.0, 0.0);
}

// ==========================================================
// BALL POSITION HANDLING
// ==========================================================
void handleBall(float px, float py) {

  unsigned long nowUs = micros();

  x = px * scalingFac;
  y = py * scalingFac;

  if (ballVisible) {

    float dt = (nowUs - lastUs) * 1e-6;

    if (dt > 0.002 && dt < 0.2) {

      float rawVx = (x - xPrev) / dt;
      float rawVy = (y - yPrev) / dt;

      vx += VEL_FILTER * (rawVx - vx);
      vy += VEL_FILTER * (rawVy - vy);
    }

  } else {

    vx = 0;
    vy = 0;
  }

  xPrev = x;
  yPrev = y;

  lastUs = nowUs;

  ballVisible = true;

  // Position errors
  float ex = x_ref - x;
  float ey = y_ref - y;

  // PD controller
  float betaDeg =
    SIGN_X * (Kp * ex - Kd * vx);

  float alphaDeg =
    -SIGN_Y * (Kp * ey - Kd * vy);

  betaDeg = constrain(
    betaDeg,
    -MAX_TILT_DEG,
    MAX_TILT_DEG
  );

  alphaDeg = constrain(
    alphaDeg,
    -MAX_TILT_DEG,
    MAX_TILT_DEG
  );

  // Calculate motor targets
  setPlatformTilt(alphaDeg, betaDeg);

  if (DEBUG && millis() - lastDebugMs > 200) {

    lastDebugMs = millis();

    Serial.print("x=");
    Serial.print(x);

    Serial.print(" y=");
    Serial.print(y);

    Serial.print(" alpha=");
    Serial.print(alphaDeg);

    Serial.print(" beta=");
    Serial.println(betaDeg);
  }
}

// ==========================================================
// SETUP
// ==========================================================
void setup() {

  Serial.begin(9600);

  // Enable DRV8825 drivers
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  // Configure motor pins
  for (int i = 0; i < 3; i++) {

    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);

    digitalWrite(STEP_PIN[i], LOW);
    digitalWrite(DIR_PIN[i], LOW);
  }

  // Calculate base joint coordinates
  for (int i = 0; i < 3; i++) {

    xp[i] = rb * cos(psi[i] * DEG_TO_RAD);
    yp[i] = rb * sin(psi[i] * DEG_TO_RAD);
  }

  // Calculate platform height at level
  float s = sin(LEVEL_ANGLE_DEG * DEG_TO_RAD);
  float c = cos(LEVEL_ANGLE_DEG * DEG_TO_RAD);

  R0 = La * s +
       sqrt(Lc * Lc - La * La * c * c);

  // Initialize motor positions
  for (int i = 0; i < 3; i++) {

    motorPosition[i] =
      MOTOR_SIGN[i] * degreesToSteps(THETA_HOME);

    motorTarget[i] = motorPosition[i];

    unsigned long now = micros();

    lastStepUs[i] = now;
    lastUpdateUs[i] = now;
  }

  // Raise platform to level
  levelPlatform();

  state = RAISING;
}

// ==========================================================
// MAIN LOOP
// ==========================================================
void loop() {

  // Continuously update all motors
  runMotors();

  // ------------------------------------------
  // STARTUP SEQUENCE
  // ------------------------------------------
  if (state != RUNNING) {

    float dx, dy;

    receiveCoordinates(dx, dy);

    if (state == RAISING) {

      if (allMotorsAtTarget()) {

        state = SETTLING;
        settleStartMs = millis();
      }

    } else if (state == SETTLING) {

      if (millis() - settleStartMs > SETTLE_MS) {

        setMotorLimits(
          MAX_SPEED_STEPS,
          ACCEL_STEPS
        );

        ballVisible = false;
        lastPacketMs = millis();

        state = RUNNING;
      }
    }

    return;
  }

  // ------------------------------------------
  // RECEIVE BALL POSITION
  // ------------------------------------------
  float px, py;

  if (receiveCoordinates(px, py)) {

    lastPacketMs = millis();

    if (px < 0 || py < 0) {

      // Ball not detected
      ballVisible = false;

      levelPlatform();

    } else {

      handleBall(px, py);
    }
  }

  // ------------------------------------------
  // SERIAL TIMEOUT
  // ------------------------------------------
  if (ballVisible &&
      millis() - lastPacketMs > TIMEOUT_MS) {

    ballVisible = false;

    levelPlatform();
  }
}
