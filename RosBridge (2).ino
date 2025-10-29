#include <Servo.h>

//=== PIN DEFINITIONS ===
#define FL_ENC_A_PIN  2   // INT0
#define FL_ENC_B_PIN 22
#define FR_ENC_A_PIN  3   // INT1
#define FR_ENC_B_PIN 23
#define RL_ENC_A_PIN 18   // INT5
#define RL_ENC_B_PIN 24
#define RR_ENC_A_PIN 19   // INT4
#define RR_ENC_B_PIN 25

#define FL_FWD_PIN    7
#define FL_BWD_PIN    8
#define FR_FWD_PIN    5
#define FR_BWD_PIN    6
#define RL_FWD_PIN    9
#define RL_BWD_PIN   10
#define RR_FWD_PIN   11
#define RR_BWD_PIN   12

#define ULTRASONIC_TRIG_PIN 26
#define ULTRASONIC_ECHO_PIN 27
#define SERVO_PIN           29
#define RELAY_PIN           55
#define LED_PIN             LED_BUILTIN

//=== PID STRUCT & PARAMETERS ===
typedef struct {
  long TargetTicksPerFrame;
  long Encoder;
  long PrevEnc;
  int  PrevInput;
  int  ITerm;
  long output;
} SetPointInfo;

static SetPointInfo pidFL, pidFR, pidRL, pidRR;
static bool pidActive = false;

static const int Kp = 20;
static const int Ki = 0;
static const int Kd = 12;
static const int Ko = 50;

//=== ENCODER COUNTS ===
volatile long cntFL = 0, cntFR = 0, cntRL = 0, cntRR = 0;

//=== SERVO ===
static Servo armServo;

//=== COMMAND BUFFER ===
static char cmdBuf[64];
static uint8_t cmdPos = 0;

//=== ENCODER ISRs ===
void flISR() { bool a = digitalRead(FL_ENC_A_PIN), b = digitalRead(FL_ENC_B_PIN); cntFL += (a == b ? 1 : -1); }
void frISR() { bool a = digitalRead(FR_ENC_A_PIN), b = digitalRead(FR_ENC_B_PIN); cntFR += (a == b ? 1 : -1); }
void rlISR() { bool a = digitalRead(RL_ENC_A_PIN), b = digitalRead(RL_ENC_B_PIN); cntRL += (a == b ? 1 : -1); }
void rrISR() { bool a = digitalRead(RR_ENC_A_PIN), b = digitalRead(RR_ENC_B_PIN); cntRR += (a == b ? 1 : -1); }

//=== MOTOR OUTPUT ===
void setMotor(int fwdPin, int bwdPin, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    analogWrite(fwdPin, pwm);
    analogWrite(bwdPin, 0);
  } else {
    analogWrite(fwdPin, 0);
    analogWrite(bwdPin, -pwm);
  }
}

void setMecanum(int vFL, int vFR, int vRL, int vRR) {
  setMotor(FL_FWD_PIN, FL_BWD_PIN, vFL);
  setMotor(FR_FWD_PIN, FR_BWD_PIN, vFR);
  setMotor(RL_FWD_PIN, RL_BWD_PIN, vRL);
  setMotor(RR_FWD_PIN, RR_BWD_PIN, vRR);
}

//=== PID CONTROL ===
void resetPIDAll() {
  SetPointInfo* arr[4] = { &pidFL, &pidFR, &pidRL, &pidRR };
  long cnts[4] = { cntFL, cntFR, cntRL, cntRR };
  for (int i = 0; i < 4; i++) {
    arr[i]->TargetTicksPerFrame = 0;
    arr[i]->Encoder            = cnts[i];
    arr[i]->PrevEnc            = cnts[i];
    arr[i]->PrevInput          = 0;
    arr[i]->ITerm              = 0;
    arr[i]->output             = 0;
  }
}

void doPIDWheel(SetPointInfo* p) {
  p->Encoder = (p == &pidFL ? cntFL : p == &pidFR ? cntFR : p == &pidRL ? cntRL : cntRR);
  int input = p->Encoder - p->PrevEnc;
  long err = p->TargetTicksPerFrame - input;
  long out = (Kp * err - Kd * (input - p->PrevInput) + p->ITerm) / Ko;
  p->PrevEnc = p->Encoder;
  out += p->output;
  if (out > 255)      out = 255;
  else if (out < -255) out = -255;
  else                  p->ITerm += Ki * err;
  p->output = out;
  p->PrevInput = input;
}

void updatePID() {
  if (!pidActive) return;
  doPIDWheel(&pidFL);
  doPIDWheel(&pidFR);
  doPIDWheel(&pidRL);
  doPIDWheel(&pidRR);
  setMecanum(pidFL.output, pidFR.output, pidRL.output, pidRR.output);
}

//=== ULTRASONIC SENSOR ===
long readDistanceCM() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  long d = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 30000);
  return d ? d / 29 / 2 : -1;
}

//=== COMMAND PARSING ===
void processCommand() {
  cmdBuf[cmdPos] = '\0';
  char* tok = strtok(cmdBuf, " \r\n");
  if (!tok) return;
  char cmd = tok[0];

  switch (cmd) {
    case 'O': { // Open-loop PWM
      int vFL = atoi(strtok(NULL, " \r\n"));
      int vFR = atoi(strtok(NULL, " \r\n"));
      int vRL = atoi(strtok(NULL, " \r\n"));
      int vRR = atoi(strtok(NULL, " \r\n"));
      pidActive = false;
      resetPIDAll();
      setMecanum(vFL, vFR, vRL, vRR);
      Serial.println("OK O");
      break;
    }
    case 'C': { // Closed-loop per-wheel
      resetPIDAll(); pidActive = true;
      pidFL.TargetTicksPerFrame = atoi(strtok(NULL, " \r\n"));
      pidFR.TargetTicksPerFrame = atoi(strtok(NULL, " \r\n"));
      pidRL.TargetTicksPerFrame = atoi(strtok(NULL, " \r\n"));
      pidRR.TargetTicksPerFrame = atoi(strtok(NULL, " \r\n"));
      Serial.println("OK C");
      break;
    }
    case 'V': { // Closed-loop chassis velocity
      int vx = atoi(strtok(NULL, " \r\n"));
      int vy = atoi(strtok(NULL, " \r\n"));
      int om = atoi(strtok(NULL, " \r\n"));
      int tFL = vx + vy + om;
      int tFR = vx - vy - om;
      int tRL = vx - vy + om;
      int tRR = vx + vy - om;
      int mx  = max(max(abs(tFL), abs(tFR)), max(abs(tRL), abs(tRR)));
      if (mx > 255) { float sc = 255.0 / mx; tFL *= sc; tFR *= sc; tRL *= sc; tRR *= sc; }
      resetPIDAll(); pidActive = true;
      pidFL.TargetTicksPerFrame = tFL;
      pidFR.TargetTicksPerFrame = tFR;
      pidRL.TargetTicksPerFrame = tRL;
      pidRR.TargetTicksPerFrame = tRR;
      Serial.println("OK V");
      break;
    }
    case 'E': // Encoders
      Serial.print("ENC "); Serial.print(cntFL); Serial.print(' ');
      Serial.print(cntFR); Serial.print(' ');
      Serial.print(cntRL); Serial.print(' ');
      Serial.println(cntRR);
      break;
    case 'P': { // Ping ultrasonic
      long d = readDistanceCM();
      if (d < 0) Serial.println("DIST ERR"); else { Serial.print("DIST "); Serial.println(d); }
      break;
    }
    case 'S': { // Servo
      int ang = atoi(strtok(NULL, " \r\n")); ang = constrain(ang, 0, 180);
      armServo.write(ang);
      Serial.print("OK S "); Serial.println(ang);
      break;
    }
    case 'R': { // Relay
      bool on = (strtok(NULL, " \r\n")[0] == '1');
      digitalWrite(RELAY_PIN, on);
      Serial.print("OK R "); Serial.println(on ? 1 : 0);
      break;
    }
    case 'L': { // LED
      bool on = (strtok(NULL, " \r\n")[0] == '1');
      digitalWrite(LED_PIN, on);
      Serial.print("OK L "); Serial.println(on ? 1 : 0);
      break;
    }
    default:
      Serial.print("ERR Unknown "); Serial.println(cmd);
      break;
  }
}

void setup() {
  Serial.begin(115200);
  // Encoder inputs
  pinMode(FL_ENC_A_PIN, INPUT_PULLUP); pinMode(FL_ENC_B_PIN, INPUT_PULLUP);
  pinMode(FR_ENC_A_PIN, INPUT_PULLUP); pinMode(FR_ENC_B_PIN, INPUT_PULLUP);
  pinMode(RL_ENC_A_PIN, INPUT_PULLUP); pinMode(RL_ENC_B_PIN, INPUT_PULLUP);
  pinMode(RR_ENC_A_PIN, INPUT_PULLUP); pinMode(RR_ENC_B_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FL_ENC_A_PIN), flISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_A_PIN), frISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_A_PIN), rlISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_A_PIN), rrISR, CHANGE);
  // Motor outputs
  int mp[] = { FL_FWD_PIN, FL_BWD_PIN, FR_FWD_PIN, FR_BWD_PIN, RL_FWD_PIN, RL_BWD_PIN, RR_FWD_PIN, RR_BWD_PIN };
  for (int i = 0; i < 8; i++) { pinMode(mp[i], OUTPUT); analogWrite(mp[i], 0); }
  // Ultrasonic sensor
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT); pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  // Servo
  armServo.attach(SERVO_PIN); armServo.write(90);
  // Relay & LED
  pinMode(RELAY_PIN, OUTPUT); pinMode(LED_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW); digitalWrite(LED_PIN, LOW);
  // Initialize PID
  resetPIDAll();
}

void loop() {
  // Read incoming USB serial commands
  while (Serial.available() && cmdPos < sizeof(cmdBuf) - 1) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdPos > 0) { processCommand(); cmdPos = 0; }
    } else {
      cmdBuf[cmdPos++] = c;
    }
  }
  // Execute PID loop
  updatePID();
}
