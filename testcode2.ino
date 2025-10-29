#include <Arduino.h>
#include <Servo.h>

// Motor Driver 1 Pins
#define M1_IN1 13  // Front‑Left
#define M1_IN2 12
#define M1_IN3 11  // Front‑Right
#define M1_IN4 10

// Motor Driver 2 Pins
#define M2_IN1  9  // Rear‑Left
#define M2_IN2  8
#define M2_IN3  7  // Rear‑Right
#define M2_IN4  6

// Encoder Pins
#define REAR_LEFT_S1   5
#define FRONT_LEFT_S1  3
#define REAR_RIGHT_S1 22
#define FRONT_RIGHT_S1 24

// Ultrasonic Sensor Pins
#define TRIG_PIN 26
#define ECHO_PIN 27

// Servo + UV relay
#define SERVO_PIN     29
#define UV_RELAY_PIN   0

Servo servoMotor;

// Encoder counts
volatile long rearLeftCount   = 0;
volatile long frontLeftCount  = 0;
volatile long rearRightCount  = 0;
volatile long frontRightCount = 0;

// Navigation constants
const long OBSTACLE_THRESHOLD = 20;  // cm
const long WALL_TARGET        = 15;  // cm
const long WALL_TOLERANCE     = 5;   // cm

// Calibrated encoder counts per degree
const float COUNTS_PER_DEGREE = 5.2; // ← replace with your measured value

// Interrupt routines
void rearLeftEncoder()   { rearLeftCount++; }
void frontLeftEncoder()  { frontLeftCount++; }
void rearRightEncoder()  { rearRightCount++; }
void frontRightEncoder() { frontRightCount++; }

void setup() {
  Serial.begin(9600);

  // Motor outputs
  pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M1_IN3, OUTPUT); pinMode(M1_IN4, OUTPUT);
  pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  pinMode(M2_IN3, OUTPUT); pinMode(M2_IN4, OUTPUT);

  // Encoders
  pinMode(REAR_LEFT_S1, INPUT);
  pinMode(FRONT_LEFT_S1, INPUT);
  pinMode(REAR_RIGHT_S1, INPUT);
  pinMode(FRONT_RIGHT_S1, INPUT);

  // Ultrasonic
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // UV relay
  pinMode(UV_RELAY_PIN, OUTPUT);
  digitalWrite(UV_RELAY_PIN, LOW);

  // Servo
  servoMotor.attach(SERVO_PIN);
  servoMotor.write(90);  // center

  // Attach interrupts
  attachInterrupt(digitalPinToInterrupt(REAR_LEFT_S1),  rearLeftEncoder,  RISING);
  attachInterrupt(digitalPinToInterrupt(FRONT_LEFT_S1), frontLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(REAR_RIGHT_S1), rearRightEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(FRONT_RIGHT_S1),frontRightEncoder,RISING);

  Serial.println("Initialization complete.");
}

void resetEncoders() {
  noInterrupts();
  rearLeftCount = frontLeftCount = rearRightCount = frontRightCount = 0;
  interrupts();
}

// Drive primitives
void moveForward() {
  digitalWrite(M1_IN1, HIGH); digitalWrite(M1_IN2, LOW);
  digitalWrite(M1_IN3, HIGH); digitalWrite(M1_IN4, LOW);
  digitalWrite(M2_IN1, HIGH); digitalWrite(M2_IN2, LOW);
  digitalWrite(M2_IN3, HIGH); digitalWrite(M2_IN4, LOW);
}

void moveBackward() {
  digitalWrite(M1_IN1, LOW); digitalWrite(M1_IN2, HIGH);
  digitalWrite(M1_IN3, LOW); digitalWrite(M1_IN4, HIGH);
  digitalWrite(M2_IN1, LOW); digitalWrite(M2_IN2, HIGH);
  digitalWrite(M2_IN3, LOW); digitalWrite(M2_IN4, HIGH);
}

void stopMotors() {
  digitalWrite(M1_IN1, LOW); digitalWrite(M1_IN2, LOW);
  digitalWrite(M1_IN3, LOW); digitalWrite(M1_IN4, LOW);
  digitalWrite(M2_IN1, LOW); digitalWrite(M2_IN2, LOW);
  digitalWrite(M2_IN3, LOW); digitalWrite(M2_IN4, LOW);
}

void strafeLeft() {
  digitalWrite(M1_IN1, LOW);  digitalWrite(M1_IN2, HIGH);
  digitalWrite(M1_IN3, HIGH); digitalWrite(M1_IN4, LOW);
  digitalWrite(M2_IN1, HIGH); digitalWrite(M2_IN2, LOW);
  digitalWrite(M2_IN3, LOW);  digitalWrite(M2_IN4, HIGH);
}

void strafeRight() {
  digitalWrite(M1_IN1, HIGH); digitalWrite(M1_IN2, LOW);
  digitalWrite(M1_IN3, LOW);  digitalWrite(M1_IN4, HIGH);
  digitalWrite(M2_IN1, LOW);  digitalWrite(M2_IN2, HIGH);
  digitalWrite(M2_IN3, HIGH); digitalWrite(M2_IN4, LOW);
}

// Open-loop turns
void turnLeft() {
  digitalWrite(M1_IN1, LOW);  digitalWrite(M1_IN2, HIGH);
  digitalWrite(M1_IN3, LOW);  digitalWrite(M1_IN4, HIGH);
  digitalWrite(M2_IN1, LOW);  digitalWrite(M2_IN2, HIGH);
  digitalWrite(M2_IN3, LOW);  digitalWrite(M2_IN4, HIGH);
}

void turnRight() {
  digitalWrite(M1_IN1, HIGH); digitalWrite(M1_IN2, LOW);
  digitalWrite(M1_IN3, HIGH); digitalWrite(M1_IN4, LOW);
  digitalWrite(M2_IN1, HIGH); digitalWrite(M2_IN2, LOW);
  digitalWrite(M2_IN3, HIGH); digitalWrite(M2_IN4, LOW);
}

// Encoder-based precise turns
void turnLeftDegrees(int deg) {
  long target = abs(deg * COUNTS_PER_DEGREE);
  resetEncoders();
  turnLeft();
  while (abs(rearLeftCount) < target) { }
  stopMotors();
}

void turnRightDegrees(int deg) {
  long target = abs(deg * COUNTS_PER_DEGREE);
  resetEncoders();
  turnRight();
  while (abs(rearRightCount) < target) { }
  stopMotors();
}

// Measure distance straight ahead
long measureDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long dur = pulseIn(ECHO_PIN, HIGH);
  return dur * 0.034 / 2;
}

// Measure left/right by rotating and returning
long measureLeftDistance() {
  turnLeftDegrees(90);
  long d = measureDistance();
  turnRightDegrees(90);
  return d;
}

long measureRightDistance() {
  turnRightDegrees(90);
  long d = measureDistance();
  turnLeftDegrees(90);
  return d;
}

// Obstacle avoidance (UV off, servo centered)
void avoidObstacles() {
  digitalWrite(UV_RELAY_PIN, LOW);
  servoMotor.write(90);

  stopMotors();
  long dF = measureDistance();
  long dL = measureLeftDistance();
  long dR = measureRightDistance();

  if (dF > OBSTACLE_THRESHOLD) {
    moveForward();
  }
  else if (dL > dR && dL > OBSTACLE_THRESHOLD) {
    turnLeftDegrees(90);
    moveForward();
  }
  else if (dR > OBSTACLE_THRESHOLD) {
    turnRightDegrees(90);
    moveForward();
  }
  else {
    turnRightDegrees(360);
  }
}

// Wall tracking (UV on + continuous servo sweep)
void trackWall() {
  digitalWrite(UV_RELAY_PIN, HIGH);

  long dR = measureRightDistance();
  long err = WALL_TARGET - dR;

  if (abs(err) <= WALL_TOLERANCE) {
    moveForward();
  }
  else if (err > 0) {
    strafeRight();
  }
  else {
    strafeLeft();
  }

  // Sweep servo (with UV on)
  for (int pos = 0; pos <= 180; pos += 30) {
    servoMotor.write(pos);
    delay(100);
  }
  for (int pos = 180; pos >= 0; pos -= 30) {
    servoMotor.write(pos);
    delay(100);
  }
}

void loop() {
  long frontDist = measureDistance();

  if (frontDist > OBSTACLE_THRESHOLD) {
    trackWall();
  } else {
    avoidObstacles();
  }

  // Debug
  Serial.print("F:"); Serial.print(frontDist);
  Serial.print("  RL:"); Serial.print(rearLeftCount);
  Serial.print("  RR:"); Serial.println(rearRightCount);
  delay(50);
}
