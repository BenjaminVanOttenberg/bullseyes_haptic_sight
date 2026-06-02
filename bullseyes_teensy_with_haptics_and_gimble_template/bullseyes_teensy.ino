// =============================================================================
//  BULL'S EYES — Teensy 4.1  ·  Haptic Telemetry Receiver
//  MUSIC 257 | Stanford CCRMA
// =============================================================================
//
//  WIRELESS ARCHITECTURE
//  ─────────────────────
//
//  OPTION A  ─ WiFi UDP  (recommended · lowest latency · no BT pairing)
//
//    [Browser App]──WebSocket──▶[bridge.py on your computer]──UDP──▶[Teensy 4.1 + AirLift]
//
//    Hardware: Adafruit AirLift FeatherWing (ESP32 SPI co-processor)
//              → SPI wired to Teensy (see WIFI HARDWARE PINS below)
//    Library:  WiFiNINA  (Arduino Library Manager)
//    Bridge:   run bridge.py on the same computer as the browser app
//
//  OPTION B  ─ Bluetooth LE / UART  (no bridge needed · shorter range)
//
//    [Browser App]──Web Bluetooth──▶[HM-10 BLE Module]──UART──▶[Teensy Serial2]
//
//    Hardware: HM-10 BLE module  (TX→pin 7, RX→pin 8, 3.3 V logic)
//    Library:  none — uses Teensy hardware Serial2
//    Web app:  switch "⇄ SERIAL / BT" button to BLE mode (see README)
//
//  OPTION C  ─ USB Serial  (wired fallback · already works in app)
//
//    [Browser App]──WebSerial──▶[Teensy USB]
//
//    No extra hardware. Baud: 115200.
//
//  PACKET FORMAT  (set FORMAT = CSV in the web app)
//  ─────────────────────────────────────────────────
//    CSV  (default):  P{id},{x},{y},{z},{vx},{vy},{vz},{conf}\n
//    NMEA:            $PTRS,{id},{x},{y},{z},{vx},{vy},{vz},{conf}*HH\r\n
//    Compact:         {id} {x} {y} {z} {vx} {vy} {vz}\n
//    Empty frame:     P0,,,,,,,\n
//
//    x, y    normalised screen position  [0.0 – 1.0]  (0,0 = top-left)
//    z       relative depth proxy        [0.0 – 1.0]
//    vx,vy,vz velocity in normalised units/s
//    conf    detection confidence        [0.0 – 1.0]
//
// =============================================================================

// ── 1. TRANSPORT SELECTION ───────────────────────────────────────────────────
// Uncomment exactly ONE:

// #define TRANSPORT_WIFI_UDP       // Option A — AirLift WiFi UDP
#define TRANSPORT_BT_UART     // Option B — HM-10 BLE on Serial2
// #define TRANSPORT_USB_SERIAL  // Option C — USB Serial (wired)

// ── 2. WiFi CONFIG  (OPTION A only) ─────────────────────────────────────────
#define WIFI_SSID         "YOUR_SSID"
#define WIFI_PASS         "YOUR_PASSWORD"
#define UDP_LISTEN_PORT   4210      // bridge.py sends to this port

// AirLift FeatherWing SPI pins (wire to Teensy 4.1):
//   AirLift CS   → Teensy pin 10  (SPI0 CS)
//   AirLift ACK  → Teensy pin 9
//   AirLift RST  → Teensy pin 6
//   AirLift GPIO0→ NC  (leave unconnected, set -1)
//   AirLift MOSI → Teensy pin 11  (SPI0 MOSI)
//   AirLift MISO → Teensy pin 12  (SPI0 MISO)
//   AirLift SCK  → Teensy pin 13  (SPI0 SCK)
#define AIRLIFT_SS        10
#define AIRLIFT_ACK       9
#define AIRLIFT_RST       6
#define AIRLIFT_GPIO0    -1

// ── 3. BLE CONFIG  (OPTION B only) ──────────────────────────────────────────
// HM-10 wired to Teensy Serial2:  TX→pin 7,  RX→pin 8,  GND=GND,  VCC=3.3V
#define BT_BAUD           115200

// ── 4. PROTOCOL CONFIG ───────────────────────────────────────────────────────
#define FMT_CSV     0    // "CSV (Teensy)" in web app
#define FMT_NMEA    1    // "NMEA-style"
#define FMT_COMPACT 2    // "COMPACT"
#define PACKET_FORMAT     FMT_CSV   // ← must match FORMAT selector in web app

#define MAX_PERSONS       4         // max simultaneous tracked people
#define PERSON_TIMEOUT_MS 500       // mark person lost after N ms silence

// ── 5. HAPTIC MOTOR CONFIG ───────────────────────────────────────────────────
// Adjust pin assignments and count to match your motor driver board.
// Teensy 4.1 PWM-capable pins: 0-9, 14-19, 22-25, 28-29, 33, 36-37.
#define NUM_HAPTIC_MOTORS 4
const uint8_t HAPTIC_PINS[NUM_HAPTIC_MOTORS] = { 2, 3, 4, 5 };
#define HAPTIC_PWM_FREQ   150       // Hz — tune to LRA resonance (~175 Hz typical)
#define HAPTIC_PWM_BITS   8         // resolution bits  → 0–255
#define HAPTIC_SMOOTH     0.25f     // low-pass α  (0=frozen, 1=instant)
#define HAPTIC_UPDATE_HZ  50        // actuator update rate (independent of stream Hz)

// ── 6. GIMBAL SERVO CONFIG ───────────────────────────────────────────────────
#define GIMBAL_ENABLED    true
#define GIMBAL_PAN_PIN    23
#define GIMBAL_TILT_PIN   22
#define GIMBAL_PAN_CENTER 90        // degrees when target is centred (x=0.5)
#define GIMBAL_TILT_CENTER 90
#define GIMBAL_FOV_DEG    60.0f     // match FOV slider in web app
#define GIMBAL_SMOOTH     0.15f     // servo smoothing α

// ── 7. DEBUG ─────────────────────────────────────────────────────────────────
#define DEBUG             true      // print parsed telemetry to USB Serial Monitor
#define DEBUG_BAUD        115200

// =============================================================================
//  Includes
// =============================================================================
#include <Arduino.h>

#if defined(TRANSPORT_WIFI_UDP)
  #include <SPI.h>
  #include <WiFiNINA.h>   // Library Manager: "WiFiNINA"
  #include <WiFiUdp.h>
#endif

#if GIMBAL_ENABLED
  #include <Servo.h>
#endif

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

/** One haptic motor output channel. */
struct HapticMotor {
  uint8_t pin;
  float   target;    // desired intensity  [0.0, 1.0]
  float   smoothed;  // low-pass output
};

/** One gimbal servo axis. */
struct GimbalAxis {
  uint8_t pin;
  float   targetDeg;
  float   smoothedDeg;
  float   centerDeg;
  float   halfFovDeg;
};

// =============================================================================
//  Globals
// =============================================================================

PersonData  persons[MAX_PERSONS];
HapticMotor motors[NUM_HAPTIC_MOTORS];

#if GIMBAL_ENABLED
  Servo      panServo, tiltServo;
  GimbalAxis panAxis  = { GIMBAL_PAN_PIN,  GIMBAL_PAN_CENTER,  GIMBAL_PAN_CENTER,  GIMBAL_PAN_CENTER,  GIMBAL_FOV_DEG / 2.0f };
  GimbalAxis tiltAxis = { GIMBAL_TILT_PIN, GIMBAL_TILT_CENTER, GIMBAL_TILT_CENTER, GIMBAL_TILT_CENTER, GIMBAL_FOV_DEG / 2.0f };
#endif

// Transport-specific state
#if defined(TRANSPORT_WIFI_UDP)
  WiFiUDP udp;
  static char udpBuf[512];
  static int  wifiStatus = WL_IDLE_STATUS;
#endif

// Line accumulator (shared across transports)
static char    lineBuf[256];
static uint8_t lineLen = 0;

// ISR-safe ring buffer (used by BT_UART serialEvent2)
#define RING_SIZE 512       // must be power-of-2
static volatile char     rxRing[RING_SIZE];
static volatile uint16_t rxHead = 0, rxTail = 0;

// Timing
static uint32_t lastPacketMs   = 0;
static uint32_t lastActuatorMs = 0;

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

#if defined(TRANSPORT_BT_UART)
void serialEvent2() {
  while (Serial2.available()) ring_push((char)Serial2.read());
}
#endif

// =============================================================================
//  Protocol Parser
// =============================================================================

/** XOR checksum verify for NMEA-style packets. */
static bool nmea_ok(const char *line) {
  const char *s = strchr(line, '$');
  const char *e = strchr(line, '*');
  if (!s || !e || e <= s + 1) return false;
  uint8_t calc = 0;
  for (const char *p = s + 1; p < e; p++) calc ^= (uint8_t)(*p);
  return (uint8_t)strtoul(e + 1, nullptr, 16) == calc;
}

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

/**
 * Parse one complete text line into the persons[] array.
 * Returns slot index (0-based) on success, -1 on parse failure or empty frame.
 *
 * Extend this function to support additional formats without touching the
 * transport or actuator layers — clean separation of concerns.
 */
static int parse_line(const char *line) {
  if (!line || line[0] == '\0') return -1;

  int   id   = 0;
  float x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0, conf = 1.0f;
  int   n   = 0;

#if PACKET_FORMAT == FMT_CSV
  // P{id},{x},{y},{z},{vx},{vy},{vz},{conf}
  if (line[0] != 'P') return -1;
  n = sscanf(line + 1, "%d,%f,%f,%f,%f,%f,%f,%f",
             &id, &x, &y, &z, &vx, &vy, &vz, &conf);
  if (n < 1) return -1;
  if (id == 0 || n < 8) {
    // Empty frame — invalidate slot 0 if it was the primary target
    if (id == 0) persons[0].valid = false;
    return -1;
  }

#elif PACKET_FORMAT == FMT_NMEA
  // $PTRS,{id},{x},{y},{z},{vx},{vy},{vz},{conf}*HH
  if (!nmea_ok(line)) return -1;
  const char *comma = strchr(line, ',');
  if (!comma) return -1;
  n = sscanf(comma + 1, "%d,%f,%f,%f,%f,%f,%f,%f",
             &id, &x, &y, &z, &vx, &vy, &vz, &conf);
  if (n < 8 || id == 0) return -1;

#elif PACKET_FORMAT == FMT_COMPACT
  // {id} {x} {y} {z} {vx} {vy} {vz}
  n = sscanf(line, "%d %f %f %f %f %f %f",
             &id, &x, &y, &z, &vx, &vy, &vz);
  if (n < 7 || id == 0) return -1;
  conf = 1.0f;
#endif

  int slot = (id - 1) % MAX_PERSONS;
  persons[slot] = { (uint8_t)id, x, y, z, vx, vy, vz, conf, millis(), true };
  lastPacketMs  = millis();
  return slot;
}

/**
 * Feed one byte into the line accumulator.
 * Calls parse_line() when '\n' arrives.
 * This function is the single entry point for all transports.
 */
static void feed_byte(char c) {
  if (c == '\r') return;
  if (c == '\n') {
    lineBuf[lineLen] = '\0';
    if (lineLen > 0) {
      int slot = parse_line(lineBuf);
      if (slot >= 0) on_telemetry(slot);   // forward declaration below
    }
    lineLen = 0;
    return;
  }
  if (lineLen < (uint8_t)(sizeof(lineBuf) - 1)) lineBuf[lineLen++] = c;
}

// =============================================================================
//  Transport Layer  (init + poll — one implementation per #define)
// =============================================================================

// ── Option A: WiFi UDP ───────────────────────────────────────────────────────
#if defined(TRANSPORT_WIFI_UDP)

static void transport_init() {
#if DEBUG
  Serial.begin(DEBUG_BAUD);
  delay(400);
  Serial.println("[BULLSEYES] transport = WiFi UDP (AirLift)");
#endif
  WiFi.setPins(AIRLIFT_SS, AIRLIFT_ACK, AIRLIFT_RST, AIRLIFT_GPIO0);
  while (wifiStatus != WL_CONNECTED) {
#if DEBUG
    Serial.printf("  Connecting to \"%s\"...\n", WIFI_SSID);
#endif
    wifiStatus = WiFi.begin(WIFI_SSID, WIFI_PASS);
    delay(3000);
  }
#if DEBUG
  Serial.print("  IP: "); Serial.println(WiFi.localIP());
  Serial.printf("  Listening on UDP port %d\n", UDP_LISTEN_PORT);
  Serial.println("  Start bridge.py on your computer.");
#endif
  udp.begin(UDP_LISTEN_PORT);
}

static void transport_poll() {
  int pktLen = udp.parsePacket();
  if (pktLen <= 0) return;
  pktLen = udp.read(udpBuf, sizeof(udpBuf) - 1);
  udpBuf[pktLen] = '\0';
  // A UDP datagram may carry multiple newline-delimited packets
  for (int i = 0; i < pktLen; i++) feed_byte(udpBuf[i]);
}

// ── Option B: BLE / UART ─────────────────────────────────────────────────────
#elif defined(TRANSPORT_BT_UART)

static void transport_init() {
  Serial2.begin(BT_BAUD);   // HM-10: TX→pin7, RX→pin8
#if DEBUG
  Serial.begin(DEBUG_BAUD);
  Serial.println("[BULLSEYES] transport = BLE UART (Serial2, HM-10)");
#endif
}

static void transport_poll() {
  // Data lands in ring buffer via serialEvent2() ISR
  char c;
  while (ring_pop(c)) feed_byte(c);
}

// ── Option C: USB Serial ─────────────────────────────────────────────────────
#elif defined(TRANSPORT_USB_SERIAL)

static void transport_init() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.println("[BULLSEYES] transport = USB Serial");
}

static void transport_poll() {
  while (Serial.available()) feed_byte((char)Serial.read());
}

#endif  // transport

// =============================================================================
//  Haptic Motor Layer
// =============================================================================

static void haptic_init() {
  analogWriteResolution(HAPTIC_PWM_BITS);
  for (int i = 0; i < NUM_HAPTIC_MOTORS; i++) {
    motors[i] = { HAPTIC_PINS[i], 0.0f, 0.0f };
    pinMode(HAPTIC_PINS[i], OUTPUT);
    analogWriteFrequency(HAPTIC_PINS[i], HAPTIC_PWM_FREQ);
    analogWrite(HAPTIC_PINS[i], 0);
  }
}

/**
 * Map telemetry for one person → per-motor target intensities.
 *
 * DEFAULT MAPPING: 2×2 bilinear grid using (x, y) position.
 *   Motor 0 = top-left    Motor 1 = top-right
 *   Motor 2 = bottom-left Motor 3 = bottom-right
 *
 * Override this function to implement:
 *   - Polar/radial arrays
 *   - Velocity-direction encoding
 *   - Z-depth amplitude modulation
 *   - Multi-person blending
 */
static void haptic_map(const PersonData &p, float out[NUM_HAPTIC_MOTORS]) {
  if (!p.valid || p.conf < 0.1f) {
    for (int i = 0; i < NUM_HAPTIC_MOTORS; i++) out[i] = 0.0f;
    return;
  }

  float speed = sqrtf(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz);
  float amp   = clamp01(speed) * clamp01(p.conf);

  float lx = clamp01(1.0f - p.x);  // left weight
  float rx = clamp01(p.x);          // right weight
  float ty = clamp01(1.0f - p.y);  // top weight
  float by = clamp01(p.y);          // bottom weight

  out[0] = lx * ty * amp;   // top-left
  out[1] = rx * ty * amp;   // top-right
  out[2] = lx * by * amp;   // bottom-left
  out[3] = rx * by * amp;   // bottom-right
}

static void haptic_write() {
  float targets[NUM_HAPTIC_MOTORS] = {};

  // Primary person drives the map; extend loop for multi-person blending
  haptic_map(persons[0], targets);

  int maxPWM = (1 << HAPTIC_PWM_BITS) - 1;
  for (int i = 0; i < NUM_HAPTIC_MOTORS; i++) {
    motors[i].target   = targets[i];
    motors[i].smoothed = motors[i].smoothed * (1.0f - HAPTIC_SMOOTH)
                       + targets[i]         * HAPTIC_SMOOTH;
    analogWrite(motors[i].pin, (int)(motors[i].smoothed * maxPWM));
  }
}

static void haptic_silence() {
  for (int i = 0; i < NUM_HAPTIC_MOTORS; i++) {
    motors[i].target = motors[i].smoothed = 0.0f;
    analogWrite(motors[i].pin, 0);
  }
}

// =============================================================================
//  Gimbal Servo Layer
// =============================================================================

#if GIMBAL_ENABLED

static void gimbal_init() {
  panServo.attach(GIMBAL_PAN_PIN);
  tiltServo.attach(GIMBAL_TILT_PIN);
  panServo.write(GIMBAL_PAN_CENTER);
  tiltServo.write(GIMBAL_TILT_CENTER);
}

/**
 * Map normalised (x, y) → pan/tilt angles.
 *   x 0.5 → pan centre,  x 0 → full left,   x 1 → full right
 *   y 0.5 → tilt centre, y 0 → full up,      y 1 → full down
 */
static void gimbal_map(const PersonData &p) {
  if (!p.valid) return;
  panAxis.targetDeg  = panAxis.centerDeg  + (p.x - 0.5f) * 2.0f * panAxis.halfFovDeg;
  tiltAxis.targetDeg = tiltAxis.centerDeg - (p.y - 0.5f) * 2.0f * tiltAxis.halfFovDeg;
}

static void gimbal_write() {
  panAxis.smoothedDeg  = panAxis.smoothedDeg  * (1.0f - GIMBAL_SMOOTH) + panAxis.targetDeg  * GIMBAL_SMOOTH;
  tiltAxis.smoothedDeg = tiltAxis.smoothedDeg * (1.0f - GIMBAL_SMOOTH) + tiltAxis.targetDeg * GIMBAL_SMOOTH;
  panServo.write( constrain((int)panAxis.smoothedDeg,  0, 180));
  tiltServo.write(constrain((int)tiltAxis.smoothedDeg, 0, 180));
}

static void gimbal_center() {
  panAxis.targetDeg  = panAxis.centerDeg;
  tiltAxis.targetDeg = tiltAxis.centerDeg;
  gimbal_write();
}

#endif  // GIMBAL_ENABLED

// =============================================================================
//  Application Logic  ─  telemetry → actuators
// =============================================================================

/**
 * Called by feed_byte() immediately after a valid packet is parsed.
 * Put any low-latency per-packet response here.
 * Actuator writes happen at HAPTIC_UPDATE_HZ in the main loop (see loop()).
 */
static void on_telemetry(int slot) {
  PersonData &p = persons[slot];

#if DEBUG
  Serial.printf("P%d  x=%.3f y=%.3f z=%.3f  v=(%.3f,%.3f,%.3f)  c=%.2f\n",
                p.id, p.x, p.y, p.z, p.vx, p.vy, p.vz, p.conf);
#endif

#if GIMBAL_ENABLED
  if (slot == 0) gimbal_map(p);   // gimbal tracks primary person
#endif
}

/** Age out stale persons. Call frequently from loop(). */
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
  haptic_init();
#if GIMBAL_ENABLED
  gimbal_init();
#endif
  transport_init();
}

void loop() {
  // ── 1. Receive data from transport ─────────────────────────────────────
  transport_poll();

  // ── 2. Age out stale tracked persons ───────────────────────────────────
  persons_tick();

  // ── 3. Drive actuators at fixed rate ───────────────────────────────────
  uint32_t now = millis();
  if (now - lastActuatorMs >= (1000u / HAPTIC_UPDATE_HZ)) {
    lastActuatorMs = now;
    haptic_write();
#if GIMBAL_ENABLED
    gimbal_write();
#endif
  }

  // ── 4. Watchdog: silence everything if stream dies ─────────────────────
  if (lastPacketMs > 0 && (now - lastPacketMs) > 2000u) {
    haptic_silence();
#if GIMBAL_ENABLED
    gimbal_center();
#endif
  }
}

// =============================================================================
//  EXTENSION POINTS  (implement in separate .cpp files as project grows)
// =============================================================================
//
//  haptic_map()     — swap in your own spatial/directional mapping algorithm
//  on_telemetry()   — add OSC output, MIDI CC, SD logging, etc.
//  parse_line()     — add binary packet support or custom fields
//  transport_poll() — replace transport entirely without touching app logic
//
//  Suggested modular file split for a larger project:
//    config.h         — all #defines
//    transport.h/.cpp — WiFi / BLE / Serial init + poll
//    protocol.h/.cpp  — parsers, packet structs
//    haptic.h/.cpp    — motor driver + mapping
//    gimbal.h/.cpp    — servo control
//    app.cpp          — on_telemetry(), setup(), loop()
//
// =============================================================================
