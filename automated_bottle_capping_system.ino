
#include <Servo.h>

// L298N Motor Driver
const int ENA = 5;
const int IN1 = 8;
const int IN2 = 4;

// Ultrasonic Sensor 1 - Cap Station
const int trig1 = 7;
const int echo1 = 6;

// Ultrasonic Sensor 2 - Pressing Station
const int trig2 = 11;
const int echo2 = 10;

// Servo Motor
const int servoPin = 9;
Servo capServo;

// Settings
const int motorSpeed = 200;

const float detectionDistance = 3.0;
const float clearDistance = 6.0;

const int servoClosed = 0;
const int servoOpen = 90;

// Timing
const unsigned long capReleaseTime = 700;
const unsigned long capSettlingTime = 500;
const unsigned long pressingPauseTime = 5000;

// System States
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

// Ultrasonic Function
float getDistance(int trigPin, int echoPin) {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);

  if (duration == 0) {
    return 999;
  }

  return duration * 0.0343 / 2;
}

// Motor Start
void motorStart() {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  analogWrite(ENA, motorSpeed);

  Serial.println("Conveyor STARTED");
}

// Motor Stop
void motorStop() {

  analogWrite(ENA, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  Serial.println("Conveyor STOPPED");
}

// Setup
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

  motorStop();

  Serial.println("Automatic Conveyor System Ready");

  delay(1000);

  motorStart();
}

// Main Program
void loop() {

  float distance;

  switch (currentState) {

    case MOVE_TO_CAP:

      distance = getDistance(trig1, echo1);

      if (distance <= detectionDistance) {

        motorStop();

        Serial.println("Bottle detected at cap station");

        capServo.write(servoOpen);

        stateStartTime = millis();
        currentState = RELEASE_CAP;
      }

      break;


    case RELEASE_CAP:

      if (millis() - stateStartTime >= capReleaseTime) {

        capServo.write(servoClosed);

        Serial.println("Cap released - Stopper closed");

        stateStartTime = millis();
        currentState = WAIT_CAP_SETTLE;
      }

      break;


    case WAIT_CAP_SETTLE:

      if (millis() - stateStartTime >= capSettlingTime) {

        motorStart();

        Serial.println("Bottle moving to pressing station");

        currentState = MOVE_TO_PRESS;
      }

      break;


    case MOVE_TO_PRESS:

      distance = getDistance(trig2, echo2);

      if (distance <= detectionDistance) {

        motorStop();

        Serial.println("Bottle detected at pressing station");

        Serial.println("Pneumatic pressing operation can begin");

        stateStartTime = millis();
        currentState = PRESSING_PAUSE;
      }

      break;


    case PRESSING_PAUSE:

      if (millis() - stateStartTime >= pressingPauseTime) {

        Serial.println("Pressing wait completed");

        motorStart();

        currentState = WAIT_PRESS_CLEAR;
      }

      break;


    case WAIT_PRESS_CLEAR:

      distance = getDistance(trig2, echo2);

      if (distance >= clearDistance) {

        Serial.println("Completed bottle cleared");

        Serial.println("Ready for next bottle");

        currentState = MOVE_TO_CAP;
      }

      break;
  }

  delay(60);
}
