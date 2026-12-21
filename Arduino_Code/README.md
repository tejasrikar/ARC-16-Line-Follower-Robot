
#include <Arduino.h>

// ==================================================
// ARC-16 SENSOR CONFIGURATION
// ==================================================

#define S0 A0
#define S1 A1
#define S2 A2
#define S3 A3
#define SENSOR_EN A4
#define SENSOR_SIG A5

#define NUM_SENSORS 16

int sensorRaw[16];
int sensorValue[16];
int sensorMin[16];
int sensorMax[16];
bool sensorArray[16];

// S0 = LEFTMOST, S15 = RIGHTMOST
const bool CHANNEL_0_IS_LEFTMOST = true;

// false = black tape gives higher raw ADC reading
// true  = black tape gives lower raw ADC reading
const bool BLACK_RAW_IS_LOWER = false;

const int weights[16] = {
  -7, -6, -5, -4,
  -3, -2, -1,  0,
   0,  1,  2,  3,
   4,  5,  6,  7
};

// ==================================================
// TB6612FNG MOTOR DRIVER
// ==================================================

#define PWMA 3
#define AIN1 5
#define AIN2 4

#define PWMB 9
#define BIN1 7
#define BIN2 8

#define STBY 6

// ==================================================
// BUTTONS AND LEDs
// ==================================================

#define CAL_BUTTON 2
#define START_BUTTON 10

#define LED1 11
#define LED2 12

// ==================================================
// SPEED SETTINGS - UPDATED
// ==================================================

const int STRAIGHT_SPEED = 255;
const int CURVE_MIN_SPEED = 165;
const int TURN_SPEED = 140;
const int LOST_LINE_SPEED = 120;

// ==================================================
// PID SETTINGS
// ==================================================

float Kp = 20.0;
float Ki = 0.0;
float Kd = 8.0;

float error = 0;
float previousError = 0;
float lastError = 0;

float integral = 0;
float filteredDerivative = 0;

const float DERIVATIVE_FILTER = 0.30;
const int MAX_CORRECTION = 230;

// ==================================================
// TURN SETTINGS
// ==================================================

const float SHARP_TURN_THRESHOLD = 6.0;

const unsigned long TURN_MIN_TIME = 120;
const unsigned long TURN_TIMEOUT = 1800;

const unsigned long RECOVERY_TIMEOUT = 2000;

// ==================================================
// ROBOT STATES
// ==================================================

bool calibrated = false;
bool started = false;

enum RobotState {
  FOLLOW_LINE,
  SHARP_TURN,
  SEARCH_LINE
};

RobotState robotState = FOLLOW_LINE;

int turnDirection = 0;

unsigned long turnStartTime = 0;
unsigned long searchStartTime = 0;
unsigned long lostStartTime = 0;

int centerFoundCount = 0;

// ==================================================
// MOTOR CONTROL
// ==================================================

void motor1run(int speed) {

  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  }
  else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    speed = -speed;
  }

  analogWrite(PWMA, speed);
}

void motor2run(int speed) {

  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  }
  else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    speed = -speed;
  }

  analogWrite(PWMB, speed);
}

void setMotorSpeed(int left, int right) {
  motor1run(left);
  motor2run(right);
}

void stopMotors() {
  setMotorSpeed(0, 0);
}

// ==================================================
// SENSOR INDEX
// ==================================================

int physicalIndex(int i) {

  if (CHANNEL_0_IS_LEFTMOST) {
    return i;
  }

  return NUM_SENSORS - 1 - i;
}

// ==================================================
// READ ARC-16
// ==================================================

void readSensors() {

  digitalWrite(SENSOR_EN, LOW);

  for (int i = 0; i < NUM_SENSORS; i++) {

    digitalWrite(S0, i & 1);
    digitalWrite(S1, (i >> 1) & 1);
    digitalWrite(S2, (i >> 2) & 1);
    digitalWrite(S3, (i >> 3) & 1);

    delayMicroseconds(10);

    sensorRaw[i] = analogRead(SENSOR_SIG);
  }
}

// ==================================================
// CALIBRATION
// ==================================================

void calibrateSensors() {

  Serial.println("CALIBRATION STARTED");
  Serial.println("Move sensors over black tape and floor.");

  calibrated = false;

  digitalWrite(LED1, LOW);
  digitalWrite(LED2, HIGH);

  stopMotors();

  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  unsigned long startTime = millis();

  while (millis() - startTime < 10000) {

    motor1run(65);
    motor2run(-65);

    readSensors();

    for (int i = 0; i < NUM_SENSORS; i++) {

      if (sensorRaw[i] < sensorMin[i]) {
        sensorMin[i] = sensorRaw[i];
      }

      if (sensorRaw[i] > sensorMax[i]) {
        sensorMax[i] = sensorRaw[i];
      }
    }

    delay(2);
  }

  stopMotors();

  calibrated = true;

  for (int i = 0; i < NUM_SENSORS; i++) {

    if (sensorMax[i] - sensorMin[i] < 50) {
      calibrated = false;
    }

    Serial.print("S");
    Serial.print(i);
    Serial.print(" MIN:");
    Serial.print(sensorMin[i]);
    Serial.print(" MAX:");
    Serial.println(sensorMax[i]);
  }

  digitalWrite(LED2, LOW);

  if (calibrated) {
    digitalWrite(LED1, HIGH);
    Serial.println("CALIBRATION SUCCESSFUL");
    Serial.println("Press START button.");
  }
  else {
    digitalWrite(LED1, LOW);
    Serial.println("CALIBRATION FAILED");
  }
}

// ==================================================
// SENSOR PROCESSING
// ==================================================

void processSensors() {

  readSensors();

  for (int i = 0; i < NUM_SENSORS; i++) {

    int raw = constrain(
      sensorRaw[i],
      sensorMin[i],
      sensorMax[i]
    );

    sensorValue[i] = map(
      raw,
      sensorMin[i],
      sensorMax[i],
      1000,
      0
    );

    sensorValue[i] = constrain(
      sensorValue[i],
      0,
      1000
    );

    if (BLACK_RAW_IS_LOWER) {
      sensorArray[i] = sensorValue[i] > 500;
    }
    else {
      sensorArray[i] = sensorValue[i] < 500;
    }
  }
}

// ==================================================
// BLACK LINE STRENGTH
// ==================================================

int getStrength(int i) {

  if (BLACK_RAW_IS_LOWER) {
    return sensorValue[i];
  }

  return 1000 - sensorValue[i];
}

// ==================================================
// CALCULATE LINE POSITION
// ==================================================

bool calculateLineError() {

  long weightedSum = 0;
  long totalStrength = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {

    if (sensorArray[i]) {

      int strength = getStrength(i);

      weightedSum +=
        (long)weights[physicalIndex(i)] * strength;

      totalStrength += strength;
    }
  }

  if (totalStrength < 100) {
    return false;
  }

  error = (float)weightedSum / totalStrength;

  return true;
}

// ==================================================
// DETECT CENTRE LINE
// ==================================================

int countCenterSensors() {

  int count = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {

    int p = physicalIndex(i);

    if (p >= 6 && p <= 9 && sensorArray[i]) {
      count++;
    }
  }

  return count;
}

// ==================================================
// DETECT SHARP LEFT OR RIGHT TURN
// ==================================================

int detectSharpTurn() {

  int leftEdge = 0;
  int rightEdge = 0;

  for (int i = 0; i < NUM_SENSORS; i++) {

    int p = physicalIndex(i);

    if (sensorArray[i]) {

      if (p <= 2) {
        leftEdge++;
      }

      if (p >= 13) {
        rightEdge++;
      }
    }
  }

  if (leftEdge >= 2 && error < -SHARP_TURN_THRESHOLD) {
    return -1;
  }

  if (rightEdge >= 2 && error > SHARP_TURN_THRESHOLD) {
    return 1;
  }

  return 0;
}

// ==================================================
// START SHARP TURN
// ==================================================

void startSharpTurn(int direction) {

  turnDirection = direction;
  robotState = SHARP_TURN;

  turnStartTime = millis();
  centerFoundCount = 0;

  integral = 0;
  previousError = 0;
  filteredDerivative = 0;

  stopMotors();

  if (direction == 1) {
    Serial.println("SHARP RIGHT TURN");
  }
  else {
    Serial.println("SHARP LEFT TURN");
  }
}

// ==================================================
// SHARP TURN EXECUTION
// ==================================================

void performSharpTurn() {

  unsigned long elapsed = millis() - turnStartTime;

  setMotorSpeed(
    turnDirection * TURN_SPEED,
    -turnDirection * TURN_SPEED
  );

  processSensors();

  int centerCount = countCenterSensors();

  if (elapsed >= TURN_MIN_TIME && centerCount >= 2) {
    centerFoundCount++;
  }
  else {
    centerFoundCount = 0;
  }

  if (centerFoundCount >= 3) {

    stopMotors();

    robotState = FOLLOW_LINE;

    error = 0;
    previousError = 0;
    lastError = 0;

    integral = 0;
    filteredDerivative = 0;

    lostStartTime = 0;

    Serial.println("TURN COMPLETED");

    return;
  }

  if (elapsed >= TURN_TIMEOUT) {

    stopMotors();

    started = false;
    robotState = FOLLOW_LINE;

    Serial.println("TURN TIMEOUT - ROBOT STOPPED");
  }
}

// ==================================================
// CURVE SPEED CONTROL
// ==================================================

int calculateCurveSpeed() {

  float deviation = abs(error);

  int reduction = map(
    constrain((int)(deviation * 100), 0, 600),
    0,
    600,
    0,
    STRAIGHT_SPEED - CURVE_MIN_SPEED
  );

  int speed = STRAIGHT_SPEED - reduction;

  return constrain(
    speed,
    CURVE_MIN_SPEED,
    STRAIGHT_SPEED
  );
}

// ==================================================
// LINE SEARCH
// ==================================================

void searchForLine() {

  if (turnDirection == 0) {
    turnDirection = (lastError >= 0) ? 1 : -1;
  }

  setMotorSpeed(
    turnDirection * TURN_SPEED,
    -turnDirection * TURN_SPEED
  );

  processSensors();

  if (calculateLineError()) {

    robotState = FOLLOW_LINE;

    previousError = error;
    integral = 0;
    filteredDerivative = 0;

    lostStartTime = 0;

    Serial.println("LINE RECOVERED");

    return;
  }

  if (millis() - searchStartTime > RECOVERY_TIMEOUT) {

    stopMotors();
    started = false;

    Serial.println("LINE NOT FOUND - ROBOT STOPPED");
  }
}

// ==================================================
// MAIN PID LINE FOLLOWING
// ==================================================

void lineFollow() {

  processSensors();

  bool lineFound = calculateLineError();

  if (!lineFound) {

    digitalWrite(LED1, LOW);

    if (lostStartTime == 0) {
      lostStartTime = millis();
    }

    if (millis() - lostStartTime > 120) {

      searchStartTime = millis();

      turnDirection = (lastError >= 0) ? 1 : -1;

      robotState = SEARCH_LINE;

      Serial.println("SEARCHING FOR LINE");

      return;
    }

    setMotorSpeed(LOST_LINE_SPEED, LOST_LINE_SPEED);

    return;
  }

  lostStartTime = 0;
  lastError = error;

  digitalWrite(LED1, HIGH);

  int sharpDirection = detectSharpTurn();

  if (sharpDirection != 0) {
    startSharpTurn(sharpDirection);
    return;
  }

  integral += error;
  integral = constrain(integral, -100, 100);

  float rawDerivative = error - previousError;

  filteredDerivative =
    DERIVATIVE_FILTER * rawDerivative +
    (1.0 - DERIVATIVE_FILTER) * filteredDerivative;

  float correction =
    Kp * error +
    Ki * integral +
    Kd * filteredDerivative;

  correction = constrain(
    correction,
    -MAX_CORRECTION,
    MAX_CORRECTION
  );

  previousError = error;

  int currentSpeed = calculateCurveSpeed();

  int leftSpeed = currentSpeed + correction;
  int rightSpeed = currentSpeed - correction;

  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  setMotorSpeed(leftSpeed, rightSpeed);
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  Serial.begin(115200);

  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(SENSOR_EN, OUTPUT);

  digitalWrite(SENSOR_EN, LOW);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(CAL_BUTTON, INPUT_PULLUP);
  pinMode(START_BUTTON, INPUT_PULLUP);

  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);

  stopMotors();

  Serial.println("==============================");
  Serial.println("ARC-16 HIGH SPEED LINE FOLLOWER");
  Serial.println("600 RPM MOTOR VERSION");
  Serial.println("Press D2 to calibrate");
  Serial.println("==============================");
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {

  if (!calibrated && digitalRead(CAL_BUTTON) == LOW) {

    delay(50);

    if (digitalRead(CAL_BUTTON) == LOW) {

      calibrateSensors();

      while (digitalRead(CAL_BUTTON) == LOW) {
        delay(10);
      }
    }
  }

  if (calibrated && !started &&
      digitalRead(START_BUTTON) == LOW) {

    delay(50);

    if (digitalRead(START_BUTTON) == LOW) {

      started = true;

      lostStartTime = 0;
      previousError = 0;
      lastError = 0;

      integral = 0;
      filteredDerivative = 0;

      turnDirection = 0;
      robotState = FOLLOW_LINE;

      Serial.println("ROBOT STARTED");

      while (digitalRead(START_BUTTON) == LOW) {
        delay(10);
      }
    }
  }

  if (!started) {
    stopMotors();
    return;
  }

  if (robotState == FOLLOW_LINE) {
    lineFollow();
  }
  else if (robotState == SHARP_TURN) {
    performSharpTurn();
  }
  else if (robotState == SEARCH_LINE) {
    searchForLine();
  }
}
