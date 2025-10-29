// Motor Driver 1 Pins
#define M1_IN1 13
#define M1_IN2 12
#define M1_IN3 11
#define M1_IN4 10

// Motor Driver 2 Pins
#define M2_IN1 9
#define M2_IN2 8
#define M2_IN3 7
#define M2_IN4 6

// Encoder Pins
#define REAR_LEFT_S1 5
#define REAR_LEFT_S2 4
#define REAR_RIGHT_S1 22
#define REAR_RIGHT_S2 23
#define FRONT_LEFT_S1 3
#define FRONT_LEFT_S2 2
#define FRONT_RIGHT_S1 24
#define FRONT_RIGHT_S2 25

// Ultrasonic Sensor Pins
#define TRIG_PIN 26
#define ECHO_PIN 27

// Servo Motor Pin
#include <Servo.h>
#define SERVO_PIN 29
Servo servoMotor;

// UV Light Relay Pin
#define UV_RELAY_PIN 0

// Variables for Encoders
volatile int rearLeftCount = 0;
volatile int rearRightCount = 0;
volatile int frontLeftCount = 0;
volatile int frontRightCount = 0;

// Interrupt Service Routines (ISR) for Encoders
void rearLeftEncoder() { rearLeftCount++; }
void rearRightEncoder() { rearRightCount++; }
void frontLeftEncoder() { frontLeftCount++; }
void frontRightEncoder() { frontRightCount++; }

void setup() {
    Serial.begin(9600);

    // Motor Driver Pins as Output
    pinMode(M1_IN1, OUTPUT);
    pinMode(M1_IN2, OUTPUT);
    pinMode(M1_IN3, OUTPUT);
    pinMode(M1_IN4, OUTPUT);
    pinMode(M2_IN1, OUTPUT);
    pinMode(M2_IN2, OUTPUT);
    pinMode(M2_IN3, OUTPUT);
    pinMode(M2_IN4, OUTPUT);

    // Encoder Pins as Input
    pinMode(REAR_LEFT_S1, INPUT);
    pinMode(REAR_LEFT_S2, INPUT);
    pinMode(REAR_RIGHT_S1, INPUT);
    pinMode(REAR_RIGHT_S2, INPUT);
    pinMode(FRONT_LEFT_S1, INPUT);
    pinMode(FRONT_LEFT_S2, INPUT);
    pinMode(FRONT_RIGHT_S1, INPUT);
    pinMode(FRONT_RIGHT_S2, INPUT);

    // Ultrasonic Sensor Pins
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    // Servo Setup
    servoMotor.attach(SERVO_PIN);

    // UV Light Relay
    pinMode(UV_RELAY_PIN, OUTPUT);
    digitalWrite(UV_RELAY_PIN, LOW); // Start UV Light Off

    // Attach Interrupts for Encoders
    attachInterrupt(digitalPinToInterrupt(REAR_LEFT_S1), rearLeftEncoder, RISING);
    attachInterrupt(digitalPinToInterrupt(REAR_RIGHT_S1), rearRightEncoder, RISING);
    attachInterrupt(digitalPinToInterrupt(FRONT_LEFT_S1), frontLeftEncoder, RISING);
    attachInterrupt(digitalPinToInterrupt(FRONT_RIGHT_S1), frontRightEncoder, RISING);
}

// Function to move motors forward
void moveForward() {
    digitalWrite(M1_IN1, HIGH);
    digitalWrite(M1_IN2, LOW);
    digitalWrite(M1_IN3, HIGH);
    digitalWrite(M1_IN4, LOW);
    digitalWrite(M2_IN1, HIGH);
    digitalWrite(M2_IN2, LOW);
    digitalWrite(M2_IN3, HIGH);
    digitalWrite(M2_IN4, LOW);
}

// Function to move motors backward
void moveBackward() {
    digitalWrite(M1_IN1, LOW);
    digitalWrite(M1_IN2, HIGH);
    digitalWrite(M1_IN3, LOW);
    digitalWrite(M1_IN4, HIGH);
    digitalWrite(M2_IN1, LOW);
    digitalWrite(M2_IN2, HIGH);
    digitalWrite(M2_IN3, LOW);
    digitalWrite(M2_IN4, HIGH);
}

// Function to stop motors
void stopMotors() {
    digitalWrite(M1_IN1, LOW);
    digitalWrite(M1_IN2, LOW);
    digitalWrite(M1_IN3, LOW);
    digitalWrite(M1_IN4, LOW);
    digitalWrite(M2_IN1, LOW);
    digitalWrite(M2_IN2, LOW);
    digitalWrite(M2_IN3, LOW);
    digitalWrite(M2_IN4, LOW);
}

// Function to measure distance with ultrasonic sensor
long measureDistance() {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    return pulseIn(ECHO_PIN, HIGH) * 0.034 / 2;
}

void loop() {
    Serial.println("Testing Motors...");
    moveForward();
    delay(2000);
    stopMotors();
    delay(1000);

    moveBackward();
    delay(2000);
    stopMotors();
    delay(1000);

    // Read Encoder Values
    Serial.print("Rear Left Encoder: "); Serial.println(rearLeftCount);
    Serial.print("Rear Right Encoder: "); Serial.println(rearRightCount);
    Serial.print("Front Left Encoder: "); Serial.println(frontLeftCount);
    Serial.print("Front Right Encoder: "); Serial.println(frontRightCount);

    // Test Ultrasonic Sensor
    long distance = measureDistance();
    Serial.print("Distance: "); Serial.print(distance); Serial.println(" cm");

    // Test Servo Motor
    Serial.println("Testing Servo Motor...");
    for (int pos = 0; pos <= 180; pos += 15) {
        servoMotor.write(pos);
        delay(200);
    }
    for (int pos = 180; pos >= 0; pos -= 15) {
        servoMotor.write(pos);
        delay(200);
    }

    // Test UV Light Relay
    Serial.println("Turning UV Light ON...");
    digitalWrite(UV_RELAY_PIN, HIGH);
    delay(2000);
    Serial.println("Turning UV Light OFF...");
    digitalWrite(UV_RELAY_PIN, LOW);
    delay(2000);

    Serial.println("Test Cycle Completed. Repeating...");
    delay(3000);
}
