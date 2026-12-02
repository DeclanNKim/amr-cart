// AMR cart wheel encoder firmware - Arduino Uno R4 WiFi
//
// Reads 4 goBILDA 5202 (13.7:1) quadrature encoders and streams the running
// counts to the Jetson over USB serial. Motors are not driven yet.
//
// Output, 50 times per second:   E,<millis>,<FL>,<FR>,<RL>,<RR>\n
// Counts are cumulative (they never reset), so the Jetson takes differences
// between lines and a dropped line loses nothing.
//
// 384.5 counts = 1 wheel revolution (28 counts/motor rev x 13.7 gearbox).

// Each encoder pin needs its own interrupt channel (IRQ) on the R4 WiFi.
// These 8 pins use channels 0,1,2,4,5,6,7,9 - all different.
const uint8_t PIN_A[4] = {2, 8, A1, A3};   // FL, FR, RL, RR
const uint8_t PIN_B[4] = {3, 12, A2, 11};

// Flip to -1 for any wheel that counts down when the cart rolls forward.
// Motors on opposite sides face opposite ways, so expect one side to need it.
const int8_t DIRECTION[4] = {1, -1, 1, -1};  // right side verified reversed; left not yet tested

const unsigned long PERIOD_MS = 20;  // 50 Hz

volatile int32_t counts[4] = {0, 0, 0, 0};
volatile uint8_t lastState[4];

// Quadrature lookup: index = (previous AB << 2) | new AB -> -1, 0 or +1.
// Invalid jumps (both channels changed at once) count as 0.
const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

inline uint8_t readState(uint8_t w) {
  return (digitalRead(PIN_A[w]) << 1) | digitalRead(PIN_B[w]);
}

inline void update(uint8_t w) {
  uint8_t s = readState(w);
  counts[w] += QUAD[(lastState[w] << 2) | s];
  lastState[w] = s;
}

void isrFL() { update(0); }
void isrFR() { update(1); }
void isrRL() { update(2); }
void isrRR() { update(3); }
void (*const ISR[4])() = {isrFL, isrFR, isrRL, isrRR};

void setup() {
  Serial.begin(115200);
  for (uint8_t w = 0; w < 4; w++) {
    pinMode(PIN_A[w], INPUT_PULLUP);
    pinMode(PIN_B[w], INPUT_PULLUP);
    lastState[w] = readState(w);
    attachInterrupt(digitalPinToInterrupt(PIN_A[w]), ISR[w], CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_B[w]), ISR[w], CHANGE);
  }
  Serial.println("# amr_encoders v1: E,millis,FL,FR,RL,RR (384.5 counts/wheel rev)");
}

void loop() {
  static unsigned long next = 0;
  unsigned long now = millis();
  if ((long)(now - next) < 0) return;
  next = now + PERIOD_MS;

  int32_t c[4];
  noInterrupts();
  for (uint8_t w = 0; w < 4; w++) c[w] = counts[w];
  interrupts();

  Serial.print("E,");
  Serial.print(now);
  for (uint8_t w = 0; w < 4; w++) {
    Serial.print(',');
    Serial.print(c[w] * DIRECTION[w]);
  }
  Serial.print('\n');
}
