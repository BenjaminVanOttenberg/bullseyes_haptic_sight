// =============================================================================
//  BULL'S EYES — Teensy 4.1  ·  BLE Telemetry Receiver
//  MUSIC 257 | Stanford CCRMA
// =============================================================================
//
//  WIRELESS ARCHITECTURE
//  ─────────────────────
//  [Browser App] ──Web Bluetooth──▶ [HM-10 BLE Module] ──UART──▶ [Teensy 4.1]
//
//  HARDWARE
//    HM-10 BLE module wired to Teensy Serial2:
//      HM-10 TX  →  Teensy pin 7  (Serial2 RX)
//      HM-10 RX  →  Teensy pin 8  (Serial2 TX)
//      HM-10 VCC →  3.3 V
//      HM-10 GND →  GND
//
//  PACKET FORMAT  (set FORMAT = CSV in web app)
//  ─────────────────────────────────────────────
//    P{id},{x},{y},{z},{vx},{vy},{vz},{conf}\n
//    Example: P1,0.5123,0.4412,0.3200,-0.0120,0.0030,-0.0050,0.92\n
//    Empty frame: P0,,,,,,,\n
//
//    x, y    normalised screen position  [0.0 – 1.0]  (0,0 = top-left)
//    z       relative depth proxy        [0.0 – 1.0]
//    vx,vy,vz velocity in normalised units/frame
//    conf    detection confidence        [0.0 – 1.0]
//
// =============================================================================

// ── CONFIG ───────────────────────────────────────────────────────────────────

#define BT_BAUD           115200    // HM-10 default baud rate

#define MAX_PERSONS       4         // max simultaneous tracked people
#define PERSON_TIMEOUT_MS 500       // mark person lost after N ms silence

#define DEBUG             true      // print parsed telemetry to USB Serial Monitor
#define DEBUG_BAUD        115200

// =============================================================================
//  Includes
// =============================================================================
#include <Arduino.h>

// =============================================================================
//  Data Structures
// =============================================================================

/** Telemetry snapshot for one tracked person. */
struct PersonData {
  uint8_t  id;            // 1-based index from web app (0 = slot empty)
  float    x, y, z;       // normalised position  [0.0, 1.0]
  float    vx, vy, vz;    // velocity in normalised units/frame
  float    conf;           // detection confidence [0.0, 1.0]
  uint32_t lastSeenMs;    // millis() at last valid packet
  bool     valid;          // false after PERSON_TIMEOUT_MS
};

// =============================================================================
//  Globals
// =============================================================================

PersonData persons[MAX_PERSONS];

// ISR-safe ring buffer for Serial2 (BLE UART)
#define RING_SIZE 512       // must be power-of-2
static volatile char     rxRing[RING_SIZE];
static volatile uint16_t rxHead = 0, rxTail = 0;

// Line accumulator
static char    lineBuf[256];
static uint8_t lineLen = 0;

static uint32_t lastPacketMs = 0;

// =============================================================================
//  Ring Buffer  (ISR-safe)
// =============================================================================

static inline void ring_push(char c) {
  uint16_t next = (rxHead + 1) & (RING_SIZE - 1);
  if (next != rxTail) { rxRing[rxHead] = c; rxHead = next; }
}

static inline bool ring_pop(char &c) {
  if (rxHead == rxTail) return false;
  c = rxRing[rxTail];
  rxTail = (rxTail + 1) & (RING_SIZE - 1);
  return true;
}

// Fills ring buffer from Serial2 interrupt
void serialEvent2() {
  while (Serial2.available()) ring_push((char)Serial2.read());
}

// =============================================================================
//  Protocol Parser  (CSV)
// =============================================================================

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

/**
 * Parse one CSV line → persons[] array.
 * Returns slot index (0-based) on success, -1 on failure or empty frame.
 *
 * Format: P{id},{x},{y},{z},{vx},{vy},{vz},{conf}
 */
static int parse_line(const char *line) {
  if (!line || line[0] != 'P') return -1;

  int   id = 0;
  float x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0, conf = 1.0f;

  int n = sscanf(line + 1, "%d,%f,%f,%f,%f,%f,%f,%f",
                 &id, &x, &y, &z, &vx, &vy, &vz, &conf);

  if (n < 1) return -1;

  if (id == 0 || n < 8) {
    // Empty frame — mark primary person lost
    if (id == 0) persons[0].valid = false;
    return -1;
  }

  int slot = (id - 1) % MAX_PERSONS;
  persons[slot] = { (uint8_t)id, x, y, z, vx, vy, vz, conf, millis(), true };
  lastPacketMs  = millis();
  return slot;
}

/**
 * Feed one byte into the line accumulator.
 * Calls parse_line() + on_telemetry() on each complete line.
 */
static void feed_byte(char c) {
  if (c == '\r') return;
  if (c == '\n') {
    lineBuf[lineLen] = '\0';
    if (lineLen > 0) {
      int slot = parse_line(lineBuf);
      if (slot >= 0) on_telemetry(slot);
    }
    lineLen = 0;
    return;
  }
  if (lineLen < (uint8_t)(sizeof(lineBuf) - 1)) lineBuf[lineLen++] = c;
}

// =============================================================================
//  Application Logic  —  implement your rendering here
// =============================================================================

/**
 * Called immediately after each valid packet is parsed.
 * Add haptic, OSC, MIDI, logging, or any other output here.
 */
static void on_telemetry(int slot) {
  PersonData &p = persons[slot];

#if DEBUG
  Serial.printf("P%d  x=%.3f y=%.3f z=%.3f  v=(%.3f,%.3f,%.3f)  conf=%.2f\n",
                p.id, p.x, p.y, p.z, p.vx, p.vy, p.vz, p.conf);
#endif

  // ── ADD YOUR CODE BELOW ───────────────────────────────────────────────────
  //
  // Examples:
  //   float speed = sqrtf(p.vx*p.vx + p.vy*p.vy + p.vz*p.vz);
  //   analogWrite(MOTOR_PIN, (int)(speed * 255));
  //
  // ─────────────────────────────────────────────────────────────────────────
}

/** Age out persons not seen within PERSON_TIMEOUT_MS. */
static void persons_tick() {
  uint32_t now = millis();
  for (int i = 0; i < MAX_PERSONS; i++) {
    if (persons[i].valid && (now - persons[i].lastSeenMs) > PERSON_TIMEOUT_MS) {
      persons[i].valid = false;
#if DEBUG
      Serial.printf("P%d  [LOST]\n", i + 1);
#endif
    }
  }
}

// =============================================================================
//  setup() & loop()
// =============================================================================

void setup() {
  memset(persons, 0, sizeof(persons));

#if DEBUG
  Serial.begin(DEBUG_BAUD);
  delay(400);
  Serial.println("[BULLSEYES] BLE UART ready — waiting for HM-10 data on Serial2");
#endif

  Serial2.begin(BT_BAUD);  // TX=pin8, RX=pin7
}

void loop() {
  // Drain ring buffer populated by serialEvent2() ISR
  char c;
  while (ring_pop(c)) feed_byte(c);

  // Age out stale persons
  persons_tick();

  // ── ADD TIMED OUTPUT HERE (e.g. at fixed Hz) ───────────────────────────
  // static uint32_t lastOut = 0;
  // if (millis() - lastOut >= 20) {   // 50 Hz
  //   lastOut = millis();
  //   // write to motors, servos, OSC, etc.
  // }
  // ─────────────────────────────────────────────────────────────────────────
}
