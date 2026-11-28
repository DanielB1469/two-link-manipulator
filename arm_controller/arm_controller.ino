/*
 * Two-link arm controller — Arduino Mega 2560 + RAMPS 1.4
 *
 *   Joint 1 -> X driver socket, output-shaft encoder A = D2,  B = D3   (RAMPS X-max / X-min headers)
 *   Joint 2 -> Y driver socket, output-shaft encoder A = D18, B = D19  (RAMPS Z-min / Z-max headers)
 *
 * Wherever the arm is when the board powers up (or resets) is step 0 and
 * encoder count 0 (home). The PC GUI (arm_gui.py) does all unit conversion;
 * this sketch only deals in motor steps and raw encoder counts.
 *
 * Encoders: quadrature, decoded x4 (600 PPR -> 2400 counts/rev) using hardware
 * interrupts on every edge of both channels. D18/D19 are Serial1's TX/RX pins,
 * so Serial1 can't be used for anything else.
 *
 * Requires the AccelStepper library (Library Manager: "AccelStepper" by Mike McCauley).
 *
 * Serial protocol — 115200 baud, one command per line:
 *   M <s1> <s2>        move both joints to absolute step targets (clamped to soft limits, no reply)
 *   V <j> <spd> <acc>  joint j (1|2) max speed [steps/s] and acceleration [steps/s^2]
 *   L <j> <min> <max>  joint j soft limits [steps]
 *   I <j> <0|1>        joint j direction invert
 *   E <0|1>            enable / disable both drivers
 *   S                  decelerate to a stop          -> "STOPPED <t1> <t2>"
 *   Z                  current position (steps and encoders) becomes 0 -> "OK Z"  (refused while moving)
 *   C <j> <steps>      overwrite joint j step counter -> "OK C j" (refused while moving)
 *   Q                  query -> "P <p1> <p2> <run1> <run2> <enabled> <enc1> <enc2> <bad1> <bad2>"
 *                      (bad = count of invalid encoder transitions: noise or too fast)
 * Boot message: "READY". Errors are "ERR <text>".
 */
#include <AccelStepper.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

// ---- RAMPS 1.4 pin map (only the X and Y sockets are used) ----
const uint8_t X_STEP_PIN   = 54;
const uint8_t X_DIR_PIN    = 55;
const uint8_t X_ENABLE_PIN = 38;
const uint8_t Y_STEP_PIN   = 60;
const uint8_t Y_DIR_PIN    = 61;
const uint8_t Y_ENABLE_PIN = 56;

// ---- Output-shaft encoders ----
// All four must be external-interrupt pins (Mega: 2, 3, 18, 19, 20, 21).
const uint8_t ENC1_A_PIN = 18;
const uint8_t ENC1_B_PIN = 19;
const uint8_t ENC2_A_PIN = 2;
const uint8_t ENC2_B_PIN = 3;

const long BAUD = 115200;
const uint8_t NUM_JOINTS = 2;

AccelStepper joint1(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);
AccelStepper joint2(AccelStepper::DRIVER, Y_STEP_PIN, Y_DIR_PIN);
AccelStepper *joints[NUM_JOINTS] = {&joint1, &joint2};
const uint8_t enablePins[NUM_JOINTS] = {X_ENABLE_PIN, Y_ENABLE_PIN};

// Soft limits in steps. Both start at 0 so nothing moves until the PC sends real limits.
long minLimit[NUM_JOINTS] = {0, 0};
long maxLimit[NUM_JOINTS] = {0, 0};
bool driversEnabled = false;

char lineBuf[64];
uint8_t lineLen = 0;
bool lineOverflow = false;

// ---- Encoder state (written by the pin-change ISRs) ----
volatile long encCount[NUM_JOINTS] = {0, 0};
volatile uint16_t encBad[NUM_JOINTS] = {0, 0};
volatile uint8_t encPrev[NUM_JOINTS] = {0, 0};

// Port input registers and bit masks, resolved once in setup() for fast ISR reads.
volatile uint8_t *encAReg[NUM_JOINTS], *encBReg[NUM_JOINTS];
uint8_t encAMask[NUM_JOINTS], encBMask[NUM_JOINTS];

// Quadrature lookup: index = (prev << 2) | cur, state = (A << 1) | B.
// +1 / -1 for a valid step, 0 for no change, 2 for an invalid (skipped) transition.
const int8_t QDEC[16] = {0, -1, 1, 2,
                         1, 0, 2, -1,
                         -1, 2, 0, 1,
                         2, 1, -1, 0};

inline uint8_t readEncState(uint8_t j) {
  return ((*encAReg[j] & encAMask[j]) ? 2 : 0) | ((*encBReg[j] & encBMask[j]) ? 1 : 0);
}

// Runs on every edge of either channel. A "bad" transition (both channels changed)
// means an edge was missed: noise, or edges closer together than the ISR can service.
inline void updateEncoder(uint8_t j) {
  uint8_t cur = readEncState(j);
  int8_t d = QDEC[(encPrev[j] << 2) | cur];
  if (d == 2) encBad[j]++;
  else encCount[j] += d;
  encPrev[j] = cur;
}

void encoder1ISR() { updateEncoder(0); }
void encoder2ISR() { updateEncoder(1); }

void setupEncoders() {
  const uint8_t aPins[NUM_JOINTS] = {ENC1_A_PIN, ENC2_A_PIN};
  const uint8_t bPins[NUM_JOINTS] = {ENC1_B_PIN, ENC2_B_PIN};
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    // Internal pull-ups suit open-collector encoders; add 1–4.7k external pull-ups on long leads.
    pinMode(aPins[j], INPUT_PULLUP);
    pinMode(bPins[j], INPUT_PULLUP);
    encAReg[j] = portInputRegister(digitalPinToPort(aPins[j]));
    encBReg[j] = portInputRegister(digitalPinToPort(bPins[j]));
    encAMask[j] = digitalPinToBitMask(aPins[j]);
    encBMask[j] = digitalPinToBitMask(bPins[j]);
  }
  delayMicroseconds(50);  // let the pull-ups settle
  for (uint8_t j = 0; j < NUM_JOINTS; j++) encPrev[j] = readEncState(j);

  attachInterrupt(digitalPinToInterrupt(ENC1_A_PIN), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_B_PIN), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A_PIN), encoder2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_B_PIN), encoder2ISR, CHANGE);
}

// ---------------------------------------------------------------------------

void setDrivers(bool on) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (!on) {
      // Halt instantly so the step counter can't run ahead of an unpowered motor.
      joints[i]->setCurrentPosition(joints[i]->currentPosition());
    }
    digitalWrite(enablePins[i], on ? LOW : HIGH);  // RAMPS enable is active LOW
  }
  driversEnabled = on;
}

long clampToLimits(uint8_t j, long v) {
  if (v < minLimit[j]) return minLimit[j];
  if (v > maxLimit[j]) return maxLimit[j];
  return v;
}

bool anyRunning() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++)
    if (joints[i]->isRunning()) return true;
  return false;
}

// "1"/"2" -> 0/1, anything else -> -1
int jointIndex(const char *tok) {
  if (!tok) return -1;
  int j = atoi(tok);
  return (j >= 1 && j <= NUM_JOINTS) ? j - 1 : -1;
}

void reportPosition() {
  long enc[NUM_JOINTS];
  uint16_t bad[NUM_JOINTS];
  noInterrupts();  // multi-byte values shared with the ISR
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    enc[j] = encCount[j];
    bad[j] = encBad[j];
  }
  interrupts();

  Serial.print(F("P "));
  Serial.print(joint1.currentPosition());
  Serial.print(' ');
  Serial.print(joint2.currentPosition());
  Serial.print(' ');
  Serial.print(joint1.isRunning() ? 1 : 0);
  Serial.print(' ');
  Serial.print(joint2.isRunning() ? 1 : 0);
  Serial.print(' ');
  Serial.print(driversEnabled ? 1 : 0);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(' ');
    Serial.print(enc[j]);
  }
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(' ');
    Serial.print(bad[j]);
  }
  Serial.println();
}

void processLine(char *line) {
  char *cmdTok = strtok(line, " \t");
  if (!cmdTok) return;

  char *args[3] = {NULL, NULL, NULL};
  uint8_t n = 0;
  char *tok;
  while (n < 3 && (tok = strtok(NULL, " \t")) != NULL) args[n++] = tok;

  switch (toupper(cmdTok[0])) {
    case 'M': {
      if (n < 2) { Serial.println(F("ERR usage: M <s1> <s2>")); return; }
      if (!driversEnabled) { Serial.println(F("ERR drivers disabled")); return; }
      for (uint8_t i = 0; i < NUM_JOINTS; i++)
        joints[i]->moveTo(clampToLimits(i, atol(args[i])));
      return;  // no ack: this is sent many times per second while dragging
    }

    case 'V': {
      int j = jointIndex(args[0]);
      if (j < 0 || n < 3) { Serial.println(F("ERR usage: V <joint> <speed> <accel>")); return; }
      float spd = atof(args[1]);
      float acc = atof(args[2]);
      if (spd <= 0 || acc <= 0) { Serial.println(F("ERR speed/accel must be > 0")); return; }
      joints[j]->setMaxSpeed(spd);
      joints[j]->setAcceleration(acc);
      Serial.print(F("OK V "));
      Serial.println(j + 1);
      return;
    }

    case 'L': {
      int j = jointIndex(args[0]);
      if (j < 0 || n < 3) { Serial.println(F("ERR usage: L <joint> <min> <max>")); return; }
      long lo = atol(args[1]);
      long hi = atol(args[2]);
      if (lo > hi) { Serial.println(F("ERR min > max")); return; }
      minLimit[j] = lo;
      maxLimit[j] = hi;
      joints[j]->moveTo(clampToLimits(j, joints[j]->targetPosition()));
      Serial.print(F("OK L "));
      Serial.println(j + 1);
      return;
    }

    case 'I': {
      int j = jointIndex(args[0]);
      if (j < 0 || n < 2) { Serial.println(F("ERR usage: I <joint> <0|1>")); return; }
      joints[j]->setPinsInverted(atoi(args[1]) != 0, false, false);
      Serial.print(F("OK I "));
      Serial.println(j + 1);
      return;
    }

    case 'E': {
      if (n < 1) { Serial.println(F("ERR usage: E <0|1>")); return; }
      setDrivers(atoi(args[0]) != 0);
      Serial.print(F("OK E "));
      Serial.println(driversEnabled ? 1 : 0);
      return;
    }

    case 'S': {
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        // stop() only works on a moving motor; for one that hasn't started, cancel the target.
        if (joints[i]->speed() == 0) joints[i]->moveTo(joints[i]->currentPosition());
        else joints[i]->stop();
      }
      Serial.print(F("STOPPED "));
      Serial.print(joint1.targetPosition());
      Serial.print(' ');
      Serial.println(joint2.targetPosition());
      return;
    }

    case 'Z': {
      if (anyRunning()) { Serial.println(F("ERR busy: stop before zeroing")); return; }
      for (uint8_t i = 0; i < NUM_JOINTS; i++) joints[i]->setCurrentPosition(0);
      noInterrupts();
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        encCount[i] = 0;
        encBad[i] = 0;
      }
      interrupts();
      Serial.println(F("OK Z"));
      return;
    }

    case 'C': {
      int j = jointIndex(args[0]);
      if (j < 0 || n < 2) { Serial.println(F("ERR usage: C <joint> <steps>")); return; }
      if (joints[j]->isRunning()) { Serial.println(F("ERR busy: stop before setting position")); return; }
      joints[j]->setCurrentPosition(atol(args[1]));
      Serial.print(F("OK C "));
      Serial.println(j + 1);
      return;
    }

    case 'Q':
      reportPosition();
      return;

    default:
      Serial.print(F("ERR unknown command: "));
      Serial.println(cmdTok);
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineOverflow) {
        Serial.println(F("ERR line too long"));
      } else if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        processLine(lineBuf);
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineOverflow = true;
    }
  }
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(BAUD);
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    pinMode(enablePins[i], OUTPUT);
    joints[i]->setMinPulseWidth(2);  // DRV8825 needs ~1.9 us; harmless for A4988/TMC
    joints[i]->setMaxSpeed(800);
    joints[i]->setAcceleration(1600);
    joints[i]->setCurrentPosition(0);  // power-on position is home
  }
  setupEncoders();   // encoder counts start at 0 = home
  setDrivers(true);  // hold the home position
  Serial.println(F("READY"));
}

void loop() {
  readSerial();
  joint1.run();
  joint2.run();
}
