// =============================================================================
//  BULL'S EYES — Teensy 4.1  ·  USB Serial Telemetry Receiver
//  MUSIC 257 | Stanford CCRMA
//  PROTOTYPE BUILD — wired USB serial from computer
// =============================================================================
//
//  CONNECTION
//    Computer (Chrome) ──USB──▶ Teensy 4.1
//    In the web app: click "⇄ SERIAL / BT", select the Teensy port, done.
//    Baud: 115200
//
//  PACKET FORMAT  (set FORMAT = CSV in web app)
//    P{id},{x},{y},{z},{vx},{vy},{vz},{conf}\n
//    Example: P1,0.5123,0.4412,0.3200,-0.0120,0.0030,-0.0050,0.92\n
//    Empty frame: P0,,,,,,,\n
//
//    x, y     normalised screen position  [0.0 – 1.0]  (0,0 = top-left)
//    z        relative depth proxy        [0.0 – 1.0]
//    vx,vy,vz velocity in normalised units/frame
//    conf     detection confidence        [0.0 – 1.0]
//
// =============================================================================

// ── CONFIG ───────────────────────────────────────────────────────────────────

#define SERIAL_BAUD       115200
#define MAX_PERSONS       1        // one person for now — bump to 4 when ready
#define PERSON_TIMEOUT_MS 500      // mark person lost after N ms silence
#define DEBUG             true     // echo parsed telemetry to Serial Monitor

// ── ESP32 SWAP ───────────────────────────────────────────────────────────────
// When your ESP32 arrives, make two changes:
//   setup():  add   Serial2.begin(115200);       // ESP32 UART: TX→pin7, RX→pin8
//   loop():   change while (Serial.available())
//             to    while (Serial2.available()) feed_byte((char)Serial2.read());
// feed_byte(), parse_line(), on_telemetry() — all unchanged.
// ─────────────────────────────────────────────────────────────────────────────

#include <Arduino.h>

// =============================================================================
//  Data Structures
// =============================================================================

struct PersonData {
  uint8_t  id;
  float    x, y, z;
  float    vx, vy, vz;
  float    conf;
  uint32_t lastSeenMs;
  bool     valid;
};

// =============================================================================
//  Globals
// =============================================================================

PersonData persons[MAX_PERSONS];

static char     lineBuf[256];
static uint8_t  lineLen      = 0;
static uint32_t lastPacketMs = 0;

// =============================================================================
//  Protocol Parser  (CSV)
// =============================================================================

static int parse_line(const char *line) {
  if (!line || line[0] != 'P') return -1;

  int   id = 0;
  float x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0, conf = 1.0f;
  int   n  = sscanf(line + 1, "%d,%f,%f,%f,%f,%f,%f,%f",
                    &id, &x, &y, &z, &vx, &vy, &vz, &conf);

  if (n < 1) return -1;
  if (id == 0 || n < 8) { if (id == 0) persons[0].valid = false; return -1; }

  int slot = (id - 1) % MAX_PERSONS;
  persons[slot] = { (uint8_t)id, x, y, z, vx, vy, vz, conf, millis(), true };
  lastPacketMs  = millis();
  return slot;
}

static void feed_byte(char c) {
#if DEBUG
  Serial.write(c);   // raw echo — remove once confirmed working
#endif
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
//  Application Logic
// =============================================================================

static void on_telemetry(int slot) {
  PersonData &p = persons[slot];

#if DEBUG
  Serial.printf("P%d  x=%.3f y=%.3f z=%.3f  v=(%.3f,%.3f,%.3f)  conf=%.2f\n",
                p.id, p.x, p.y, p.z, p.vx, p.vy, p.vz, p.conf);
#endif

  // ── ADD YOUR CODE HERE ────────────────────────────────────────────────────
}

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
  Serial.begin(SERIAL_BAUD);
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'r') { Serial.println("[RESET]"); SCB_AIRCR = 0x05FA0004; }
    else feed_byte(c);
  }

  persons_tick();

#if DEBUG
  // Heartbeat — prints every 2 s so you can confirm the Teensy is alive
  // even when no web app data is arriving.
  static uint32_t lastBeat = 0;
  uint32_t now = millis();
  if (now - lastBeat >= 2000) {
    lastBeat = now;
    Serial.printf("[HEARTBEAT] uptime=%lus  persons=%d  lastPkt=%lums ago\n",
                  now / 1000,
                  persons[0].valid ? 1 : 0,
                  lastPacketMs ? now - lastPacketMs : 0);
  }
#endif
}
