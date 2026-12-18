#include <Servo.h>

// L298N motor driver
const int ENA = 5;
const int IN1 = 8;
const int IN2 = 4;

// HC-SR04 sensor 1: cap station
const int trig1 = 7;
const int echo1 = 6;

// HC-SR04 sensor 2: pressing station
const int trig2 = 11;
const int echo2 = 10;

// Servo: cap stopper
const int servoPin = 9;
Servo capServo;

// Settings
const int motorSpeed = 200;
const float detectionDistance = 3.0;
const float clearDistance = 6.0;

const int servoClosed = 0;
const int servoOpen = 90;

const unsigned long capReleaseTime = 700;
const unsigned long capSettlingTime = 500;

// This is a waiting interval for the independent pneumatic operation.
// Increase it to cover the full press AND safe cylinder retraction time.
// A timer does not confirm cylinder position.
const unsigned long pressingPauseTime = 5000;

enum State {
  MOVE_TO_CAP,
  RELEASE_CAP,
  WAIT_CAP_SETTLE,
  MOVE_TO_PRESS,
  PRESSING_PAUSE,
  WAIT_PRESS_CLEAR
};

State currentState = MOVE_TO_CAP;
unsigned long stateStartTime = 0;
unsigned long lastTelemetryTime = 0;

float distance1 = 999;
float distance2 = 999;
bool motorRunning = false;
bool servoIsOpen = false;
unsigned long completedBottles = 0;

const char* stateName() {
  switch (currentState) {
    case MOVE_TO_CAP:       return "MOVING_TO_CAP";
    case RELEASE_CAP:       return "RELEASING_CAP";
    case WAIT_CAP_SETTLE:   return "CAP_SETTLING";
    case MOVE_TO_PRESS:     return "MOVING_TO_PRESS";
    case PRESSING_PAUSE:    return "PRESSING_PAUSE";
    case WAIT_PRESS_CLEAR:  return "WAITING_CLEAR";
    default:                return "UNKNOWN";
  }
}

float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);
  if (duration == 0) return 999.0;
  return duration * 0.0343 / 2.0;
}

void motorStart() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, motorSpeed);
  motorRunning = true;
}

void motorStop() {
  analogWrite(ENA, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  motorRunning = false;
}

void sendTelemetry() {
  // CSV format consumed by the laptop dashboard:
  // DATA,distance1,distance2,state,motor,servo,bottle_count
  Serial.print("DATA,");
  Serial.print(distance1, 1);
  Serial.print(",");
  Serial.print(distance2, 1);
  Serial.print(",");
  Serial.print(stateName());
  Serial.print(",");
  Serial.print(motorRunning ? "RUNNING" : "STOPPED");
  Serial.print(",");
  Serial.print(servoIsOpen ? "OPEN" : "CLOSED");
  Serial.print(",");
  Serial.println(completedBottles);
}

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(trig1, OUTPUT);
  pinMode(echo1, INPUT);
  pinMode(trig2, OUTPUT);
  pinMode(echo2, INPUT);

  capServo.attach(servoPin);
  capServo.write(servoClosed);
  servoIsOpen = false;

  motorStop();
  delay(1000);
  motorStart();
}

void loop() {
  // Read the sensors one after another with a gap to reduce crosstalk.
  distance1 = getDistance(trig1, echo1);
  delay(60);
  distance2 = getDistance(trig2, echo2);

  switch (currentState) {
    case MOVE_TO_CAP:
      if (distance1 <= detectionDistance) {
        motorStop();
        capServo.write(servoOpen);
        servoIsOpen = true;
        stateStartTime = millis();
        currentState = RELEASE_CAP;
      }
      break;

    case RELEASE_CAP:
      if (millis() - stateStartTime >= capReleaseTime) {
        capServo.write(servoClosed);
        servoIsOpen = false;
        stateStartTime = millis();
        currentState = WAIT_CAP_SETTLE;
      }
      break;

    case WAIT_CAP_SETTLE:
      if (millis() - stateStartTime >= capSettlingTime) {
        motorStart();
        currentState = MOVE_TO_PRESS;
      }
      break;

    case MOVE_TO_PRESS:
      if (distance2 <= detectionDistance) {
        motorStop();
        stateStartTime = millis();
        currentState = PRESSING_PAUSE;
      }
      break;

    case PRESSING_PAUSE:
      // The pneumatic cylinder is operated independently.
      // Conveyor restarts after this configured waiting interval.
      if (millis() - stateStartTime >= pressingPauseTime) {
        motorStart();
        currentState = WAIT_PRESS_CLEAR;
      }
      break;

    case WAIT_PRESS_CLEAR:
      if (distance2 >= clearDistance) {
        completedBottles++;
        currentState = MOVE_TO_CAP;
      }
      break;
  }

  if (millis() - lastTelemetryTime >= 250) {
    sendTelemetry();
    lastTelemetryTime = millis();
  }
}
