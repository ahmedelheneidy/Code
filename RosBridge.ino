//=== INCLUDE & PIN DEFINITIONS ===
#include <Servo.h>

// Encoder pins
#define FL_ENC_A_PIN  2   // INT0
#define FL_ENC_B_PIN 22
#define FR_ENC_A_PIN  3   // INT1
#define FR_ENC_B_PIN 23
#define RL_ENC_A_PIN 18   // INT5
#define RL_ENC_B_PIN 24
#define RR_ENC_A_PIN 19   // INT4
#define RR_ENC_B_PIN 25

// Motor driver pins
#define FL_FWD_PIN    7
#define FL_BWD_PIN    8
#define FR_FWD_PIN    5
#define FR_BWD_PIN    6
#define RL_FWD_PIN    9
#define RL_BWD_PIN   10
#define RR_FWD_PIN   11
#define RR_BWD_PIN   12

// Ultrasonic sensor pins
#define ULTRASONIC_TRIG_PIN 26
#define ULTRASONIC_ECHO_PIN 27
#define ULTRA_SERVO_PIN     28  // New servo pin

// Other peripherals
#define RELAY_PIN           53
#define LED_PIN             LED_BUILTIN

//=== PID STRUCT & PARAMETERS ===
typedef struct {
  long TargetTicksPerFrame;
  long Encoder;
  long PrevEnc;
  int  PrevInput;
  long ITerm;
  long output;
} SetPointInfo;

static SetPointInfo pidFL, pidFR, pidRL, pidRR;
static bool pidActive = false;

static const long Kp = 20;
static const long Ki = 1;    // adjusted for integer scale
static const long Kd = 12;
static const long Ko = 50;

//=== ENCODER COUNTS ===
volatile long cntFL = 0, cntFR = 0, cntRL = 0, cntRR = 0;

//=== SERVOS ===
static Servo armServo;
static Servo ultraServo;       // New ultrasonic servo

//=== COMMAND BUFFER ===
static char cmdBuf[64];
static uint8_t cmdPos = 0;

//=== ENCODER ISRs ===
void flISR() { bool a = PIND & (1<<PIND2); bool b = digitalRead(FL_ENC_B_PIN); cntFL += (a == b ? 1 : -1); }
void frISR() { bool a = PIND & (1<<PIND3); bool b = digitalRead(FR_ENC_B_PIN); cntFR += (a == b ? 1 : -1); }
void rlISR() { bool a = PIND & (1<<PIND2); bool b = digitalRead(RL_ENC_B_PIN); cntRL += (a == b ? 1 : -1); }
void rrISR() { bool a = PIND & (1<<PIND3); bool b = digitalRead(RR_ENC_B_PIN); cntRR += (a == b ? 1 : -1); }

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
  noInterrupts();
  long cnts[4] = { cntFL, cntFR, cntRL, cntRR };
  interrupts();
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
  noInterrupts();
  p->Encoder = (p == &pidFL ? cntFL : p == &pidFR ? cntFR : p == &pidRL ? cntRL : cntRR);
  interrupts();
  int input = p->Encoder - p->PrevEnc;
  long err = p->TargetTicksPerFrame - input;
  long dTerm = (input - p->PrevInput);
  long pTerm = Kp * err;
  long iTerm = p->ITerm + Ki * err;
  long raw = (pTerm - Kd * dTerm + iTerm) / Ko;
  long out = p->output + raw;

  // Clamp output
  out = constrain(out, -255, 255);
  p->output = out;

  // Anti-windup: clamp ITerm separately
  p->ITerm = constrain(iTerm, -Ko * 255, Ko * 255);
  p->PrevEnc = p->Encoder;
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
    case 'O': {
      // Open-loop PWM: O vFL vFR vRL vRR
      char* t1 = strtok(NULL, " \r\n");
      char* t2 = strtok(NULL, " \r\n");
      char* t3 = strtok(NULL, " \r\n");
      char* t4 = strtok(NULL, " \r\n");
      if (!t1||!t2||!t3||!t4) { Serial.println("ERR Args"); break; }
      int vFL = atoi(t1), vFR = atoi(t2), vRL = atoi(t3), vRR = atoi(t4);
      pidActive = false;
      resetPIDAll();
      setMecanum(vFL, vFR, vRL, vRR);
      Serial.println("OK O");
      break;
    }
    case 'C': {
      // Closed-loop per-wheel: C tFL tFR tRL tRR
      char* t1 = strtok(NULL, " \r\n");
      char* t2 = strtok(NULL, " \r\n");
      char* t3 = strtok(NULL, " \r\n");
      char* t4 = strtok(NULL, " \r\n");
      if (!t1||!t2||!t3||!t4) { Serial.println("ERR Args"); break; }
      resetPIDAll(); pidActive = true;
      pidFL.TargetTicksPerFrame = atol(t1);
      pidFR.TargetTicksPerFrame = atol(t2);
      pidRL.TargetTicksPerFrame = atol(t3);
      pidRR.TargetTicksPerFrame = atol(t4);
      Serial.println("OK C");
      break;
    }
    case 'V': {
      // Closed-loop chassis: V vx vy om
      char* t1 = strtok(NULL, " \r\n");
      char* t2 = strtok(NULL, " \r\n");
      char* t3 = strtok(NULL, " \r\n");
      if (!t1||!t2||!t3) { Serial.println("ERR Args"); break; }
      int vx = atoi(t1), vy = atoi(t2), om = atoi(t3);
      int tFL = vx + vy + om;
      int tFR = vx - vy - om;
      int tRL = vx - vy + om;
      int tRR = vx + vy - om;
      int mx = max(max(abs(tFL), abs(tFR)), max(abs(tRL), abs(tRR)));
      if (mx > 255) {
        float sc = 255.0 / mx;
        tFL = round(tFL*sc); tFR = round(tFR*sc);
        tRL = round(tRL*sc); tRR = round(tRR*sc);
      }
      resetPIDAll(); pidActive = true;
      pidFL.TargetTicksPerFrame = tFL;
      pidFR.TargetTicksPerFrame = tFR;
      pidRL.TargetTicksPerFrame = tRL;
      pidRR.TargetTicksPerFrame = tRR;
      Serial.println("OK V");
      break;
    }
    case 'E': // Encoders
      {
        noInterrupts();
        long a = cntFL, b = cntFR, c = cntRL, d = cntRR;
        interrupts();
        Serial.print("ENC "); Serial.print(a); Serial.print(' ');
        Serial.print(b); Serial.print(' ');
        Serial.print(c); Serial.print(' ');
        Serial.println(d);
      }
      break;
    case 'P': { // Ping ultrasonic
      long d = readDistanceCM();
      if (d < 0) Serial.println("DIST ERR");
      else { Serial.print("DIST "); Serial.println(d); }
      break;
    }
    case 'S': { // Servo (arm)
      char* t1 = strtok(NULL, " \r\n");
      if (!t1) { Serial.println("ERR Args"); break; }
      int ang = constrain(atoi(t1), 0, 180);
      armServo.write(ang);
      Serial.print("OK S "); Serial.println(ang);
      break;
    }
    case 'R': { // Relay
      char* t1 = strtok(NULL, " \r\n");
      if (!t1) { Serial.println("ERR Args"); break; }
      bool on = (t1[0]=='1');
      digitalWrite(RELAY_PIN, on);
      Serial.print("OK R "); Serial.println(on?1:0);
      break;
    }
    case 'L': { // LED
      char* t1 = strtok(NULL, " \r\n");
      if (!t1) { Serial.println("ERR Args"); break; }
      bool on = (t1[0]=='1');
      digitalWrite(LED_PIN, on);
      Serial.print("OK L "); Serial.println(on?1:0);
      break;
    }
    case 'M': { // Move ultrasonic servo: M <L|F|R>
      char* t1 = strtok(NULL, " \r\n");
      if (!t1) { Serial.println("ERR Args"); break; }
      int angle;
      switch (t1[0]) {
        case 'L': angle = 180; break;
        case 'F': angle = 90; break;
        case 'R': angle = 10;  break;
        default: Serial.println("ERR Dir"); return;
      }
      ultraServo.write(angle);
      Serial.print("OK M "); Serial.println(angle);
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
  pinMode(FL_ENC_A_PIN, INPUT_PULLUP);
  pinMode(FL_ENC_B_PIN, INPUT_PULLUP);
  pinMode(FR_ENC_A_PIN, INPUT_PULLUP);
  pinMode(FR_ENC_B_PIN, INPUT_PULLUP);
  pinMode(RL_ENC_A_PIN, INPUT_PULLUP);
  pinMode(RL_ENC_B_PIN, INPUT_PULLUP);
  pinMode(RR_ENC_A_PIN, INPUT_PULLUP);
  pinMode(RR_ENC_B_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FL_ENC_A_PIN), flISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_A_PIN), frISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_A_PIN), rlISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_A_PIN), rrISR, CHANGE);

  // Motor outputs
  int mp[] = { FL_FWD_PIN, FL_BWD_PIN, FR_FWD_PIN, FR_BWD_PIN,
               RL_FWD_PIN, RL_BWD_PIN, RR_FWD_PIN, RR_BWD_PIN };
  for (int i = 0; i < 8; i++) {
    pinMode(mp[i], OUTPUT);
    analogWrite(mp[i], 0);
  }

  // Ultrasonic sensor
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  // Servos
  armServo.attach(29);
  armServo.write(90);
  ultraServo.attach(ULTRA_SERVO_PIN);
  ultraServo.write(90); // default forward

  // Relay & LED
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  // Initialize PID
  resetPIDAll();
}

void loop() {
  // Read incoming USB serial commands
  while (Serial.available() && cmdPos < sizeof(cmdBuf) - 1) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdPos > 0) { processCommand(); }
      cmdPos = 0;
    } else {
      cmdBuf[cmdPos++] = c;
    }
  }
  // Execute PID loop
  updatePID();
}
