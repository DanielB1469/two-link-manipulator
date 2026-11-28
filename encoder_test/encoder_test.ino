/*
 * Encoder wiring test — Arduino Mega 2560 + RAMPS 1.4
 *
 * Upload, open Serial Monitor at 115200 baud, and turn each output shaft slowly by hand.
 * Every 200 ms it prints the raw level of each encoder pin, the edge count per pin, and the
 * decoded position:
 *
 *   J1 A(D2)=1 B(D3)=0 edges 12/11 count +23 | J2 A(D18)=1 B(D19)=1 edges 0/0 count +0
 *
 * What to look for while turning a shaft:
 *   - levels stuck at 1, edges 0  -> no signal: encoder unpowered, wrong pin, or wire not connected
 *   - levels stuck at 0, edges 0  -> pin shorted to GND, or signal and GND swapped on the header
 *   - A edges but no B edges (or vice versa) -> that one channel isn't connected
 *   - edges on both, count moving  -> wiring is good; re-upload arm_controller.ino
 */

const uint8_t ENC1_A_PIN = 2;
const uint8_t ENC1_B_PIN = 3;
const uint8_t ENC2_A_PIN = 18;
const uint8_t ENC2_B_PIN = 19;

volatile unsigned long edges[4] = {0, 0, 0, 0};
volatile long count[2] = {0, 0};
volatile uint8_t prevState[2] = {0, 0};

const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

uint8_t state(uint8_t a, uint8_t b) { return (digitalRead(a) << 1) | digitalRead(b); }

void update1() {
  uint8_t s = state(ENC1_A_PIN, ENC1_B_PIN);
  count[0] += QDEC[(prevState[0] << 2) | s];
  prevState[0] = s;
}
void update2() {
  uint8_t s = state(ENC2_A_PIN, ENC2_B_PIN);
  count[1] += QDEC[(prevState[1] << 2) | s];
  prevState[1] = s;
}
void isr1A() { edges[0]++; update1(); }
void isr1B() { edges[1]++; update1(); }
void isr2A() { edges[2]++; update2(); }
void isr2B() { edges[3]++; update2(); }

void setup() {
  Serial.begin(115200);
  const uint8_t pins[4] = {ENC1_A_PIN, ENC1_B_PIN, ENC2_A_PIN, ENC2_B_PIN};
  for (uint8_t i = 0; i < 4; i++) pinMode(pins[i], INPUT_PULLUP);
  delay(10);
  prevState[0] = state(ENC1_A_PIN, ENC1_B_PIN);
  prevState[1] = state(ENC2_A_PIN, ENC2_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENC1_A_PIN), isr1A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_B_PIN), isr1B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A_PIN), isr2A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_B_PIN), isr2B, CHANGE);
  Serial.println(F("Encoder test running — turn the shafts by hand"));
}

void loop() {
  unsigned long e[4];
  long c[2];
  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) e[i] = edges[i];
  c[0] = count[0];
  c[1] = count[1];
  interrupts();

  char line[120];
  snprintf(line, sizeof(line),
           "J1 A(D2)=%d B(D3)=%d edges %lu/%lu count %+ld | J2 A(D18)=%d B(D19)=%d edges %lu/%lu count %+ld",
           digitalRead(ENC1_A_PIN), digitalRead(ENC1_B_PIN), e[0], e[1], c[0],
           digitalRead(ENC2_A_PIN), digitalRead(ENC2_B_PIN), e[2], e[3], c[1]);
  Serial.println(line);
  delay(200);
}
