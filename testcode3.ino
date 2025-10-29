// Motor Test Sketch with PWM Speed Control (Speed = 70)
// Moves: forward, backward, strafe left, strafe right, rotate left, rotate right

// Motor Driver 1 Pins (Front‑Left & Front‑Right)
#define M1_IN1 13
#define M1_IN2 12
#define M1_IN3 11
#define M1_IN4 10

// Motor Driver 2 Pins (Rear‑Left & Rear‑Right)
#define M2_IN1  9
#define M2_IN2  8
#define M2_IN3  7
#define M2_IN4  6

// PWM speed (0–255)
const int PWM_SPEED = 70;

// Duration constants (milliseconds)
const unsigned long MOVE_TIME = 2000;
const unsigned long STOP_TIME = 1000;

void setup() {
  // Configure all motor pins as outputs
  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M1_IN3, OUTPUT);
  pinMode(M1_IN4, OUTPUT);
  pinMode(M2_IN1, OUTPUT);
  pinMode(M2_IN2, OUTPUT);
  pinMode(M2_IN3, OUTPUT);
  pinMode(M2_IN4, OUTPUT);

  // Initialize Serial for debug
  Serial.begin(9600);

  // Ensure all motors are stopped
  stopMotors();
  Serial.println("Motor PWM test starting...");
}

void loop() {
  // 1. Forward
  Serial.println("Moving forward");
  moveForward();
  delay(MOVE_TIME);
  stopAndPause();

  // 2. Backward
  Serial.println("Moving backward");
  moveBackward();
  delay(MOVE_TIME);
  stopAndPause();

  // 3. Strafe Left
  Serial.println("Strafing left");
  strafeLeft();
  delay(MOVE_TIME);
  stopAndPause();

  // 4. Strafe Right
  Serial.println("Strafing right");
  strafeRight();
  delay(MOVE_TIME);
  stopAndPause();

  // 5. Rotate Left (CCW)
  Serial.println("Rotating left");
  rotateLeft();
  delay(MOVE_TIME);
  stopAndPause();

  // 6. Rotate Right (CW)
  Serial.println("Rotating right");
  rotateRight();
  delay(MOVE_TIME);
  stopAndPause();

  // Repeat cycle
}

// Helper: stop all motors, then pause
void stopAndPause() {
  stopMotors();
  delay(STOP_TIME);
}

// Drive primitives with PWM

void moveForward() {
  // Front‑left & front‑right & rear‑left & rear‑right forward
  analogWrite(M1_IN1, PWM_SPEED); analogWrite(M1_IN2, 0);
  analogWrite(M1_IN3, PWM_SPEED); analogWrite(M1_IN4, 0);
  analogWrite(M2_IN1, PWM_SPEED); analogWrite(M2_IN2, 0);
  analogWrite(M2_IN3, PWM_SPEED); analogWrite(M2_IN4, 0);
}

void moveBackward() {
  // All wheels reverse
  analogWrite(M1_IN1, 0); analogWrite(M1_IN2, PWM_SPEED);
  analogWrite(M1_IN3, 0); analogWrite(M1_IN4, PWM_SPEED);
  analogWrite(M2_IN1, 0); analogWrite(M2_IN2, PWM_SPEED);
  analogWrite(M2_IN3, 0); analogWrite(M2_IN4, PWM_SPEED);
}

void strafeLeft() {
  // FL backward, FR forward, RL forward, RR backward
  analogWrite(M1_IN1, 0);             analogWrite(M1_IN2, PWM_SPEED);
  analogWrite(M1_IN3, PWM_SPEED);     analogWrite(M1_IN4, 0);
  analogWrite(M2_IN1, PWM_SPEED);     analogWrite(M2_IN2, 0);
  analogWrite(M2_IN3, 0);             analogWrite(M2_IN4, PWM_SPEED);
}

void strafeRight() {
  // FL forward, FR backward, RL backward, RR forward
  analogWrite(M1_IN1, PWM_SPEED);     analogWrite(M1_IN2, 0);
  analogWrite(M1_IN3, 0);             analogWrite(M1_IN4, PWM_SPEED);
  analogWrite(M2_IN1, 0);             analogWrite(M2_IN2, PWM_SPEED);
  analogWrite(M2_IN3, PWM_SPEED);     analogWrite(M2_IN4, 0);
}

void rotateLeft() {
  // Spin CCW: all wheels rotate left
  analogWrite(M1_IN1, 0);             analogWrite(M1_IN2, PWM_SPEED);
  analogWrite(M1_IN3, 0);             analogWrite(M1_IN4, PWM_SPEED);
  analogWrite(M2_IN1, 0);             analogWrite(M2_IN2, PWM_SPEED);
  analogWrite(M2_IN3, 0);             analogWrite(M2_IN4, PWM_SPEED);
}

void rotateRight() {
  // Spin CW: all wheels rotate right
  analogWrite(M1_IN1, PWM_SPEED);     analogWrite(M1_IN2, 0);
  analogWrite(M1_IN3, PWM_SPEED);     analogWrite(M1_IN4, 0);
  analogWrite(M2_IN1, PWM_SPEED);     analogWrite(M2_IN2, 0);
  analogWrite(M2_IN3, PWM_SPEED);     analogWrite(M2_IN4, 0);
}

void stopMotors() {
  analogWrite(M1_IN1, 0); analogWrite(M1_IN2, 0);
  analogWrite(M1_IN3, 0); analogWrite(M1_IN4, 0);
  analogWrite(M2_IN1, 0); analogWrite(M2_IN2, 0);
  analogWrite(M2_IN3, 0); analogWrite(M2_IN4, 0);
}
