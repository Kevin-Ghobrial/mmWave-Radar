/*
  Spatial Awareness Wearable - RD-03D V2 Prototype
  Board: ESP32 Dev Module (Arduino-ESP32 core 3.x)
  Radar: Ai-Thinker RD-03D V2, UART at 256000 baud

  Wiring:
    RD-03D V2 5V  -> ESP32 5V (with adequate 5V supply)
    RD-03D V2 GND -> ESP32 GND
    RD-03D V2 TX  -> ESP32 GPIO16 (RX2)
    RD-03D V2 RX  -> ESP32 GPIO17 (TX2)
    LED/status     -> GPIO2 (on boards with an onboard LED here)

  Serial Monitor: 115200 baud
    '+' increases proximity threshold by 0.25 m
    '-' decreases proximity threshold by 0.25 m
    'h' prints help

  This is an experimental proximity-awareness prototype, NOT a safety device.
  A silent radar means UNKNOWN, not that the area is clear.
*/

#include <Arduino.h>
#include <HardwareSerial.h>
#include <math.h>

// --------------------- User-adjustable parameters ---------------------
constexpr uint8_t LED_PIN = 2;
constexpr int RADAR_RX_PIN = 16;
constexpr int RADAR_TX_PIN = 17;
constexpr uint32_t RADAR_BAUD = 256000;
constexpr uint32_t PC_BAUD = 115200;

constexpr uint32_t TARGET_PRINT_INTERVAL_MS = 500;    // At most 2 summaries/s
constexpr uint32_t HEALTH_PRINT_INTERVAL_MS = 1000;   // Always prints, even if radar silent
constexpr uint32_t RADAR_STALE_TIMEOUT_MS = 1200;
constexpr uint32_t PARTIAL_FRAME_TIMEOUT_MS = 150;

float proximityEnterM = 1.00f;
constexpr float PROXIMITY_EXIT_MARGIN_M = 0.20f;
constexpr float MIN_TRUSTED_ALERT_DISTANCE_M = 0.20f; // Ignore suspect ultra-close echoes
constexpr uint8_t CONFIRM_ENTER_FRAMES = 2;
constexpr uint8_t CONFIRM_EXIT_FRAMES = 2;

constexpr uint32_t MIN_VELOCITY_DT_MS = 30;
constexpr uint32_t MAX_VELOCITY_DT_MS = 500;
constexpr float MAX_ASSOCIATION_SPEED_MPS = 6.0f;     // Loose gate, not a safety guarantee
constexpr float ASSOCIATION_POSITION_TOLERANCE_M = 0.20f;
constexpr float VELOCITY_SMOOTHING_ALPHA = 0.45f;

// ----------------------------- Data types -----------------------------
struct Target {
  int16_t x = 0;               // millimeters
  int16_t y = 0;               // millimeters
  int16_t radialCms = 0;       // radar-reported radial velocity (cm/s)
  uint16_t resolutionMm = 0;   // NOT distance to target
  bool present = false;
};

struct Motion {
  float vx = 0.0f;             // meters/second
  float vy = 0.0f;             // meters/second
  bool valid = false;
};

HardwareSerial radar(2);
Target targets[3];
Target previousTargets[3];
Motion motions[3];

constexpr uint8_t FRAME_LENGTH = 30;
const uint8_t FRAME_HEADER[] = {0xAA, 0xFF, 0x03, 0x00};
uint8_t frame[FRAME_LENGTH];
uint8_t frameIndex = 0;
uint32_t lastPartialByteMs = 0;

uint32_t lastFrameMs = 0;
uint32_t previousMotionFrameMs = 0;
uint32_t lastTargetPrintMs = 0;
uint32_t lastHealthPrintMs = 0;
bool everReceivedFrame = false;
bool havePreviousMotionFrame = false;
bool radarStale = true;

bool proximityActive = false;
uint8_t enterConfirmCount = 0;
uint8_t exitConfirmCount = 0;

uint32_t totalBytes = 0;
uint32_t totalFrames = 0;
uint32_t badFrames = 0;
uint32_t bytesAtLastHealth = 0;
uint32_t framesAtLastHealth = 0;

// One-shot raw UART capture to diagnose unexpected bytes and framing.
// Automatically captures the first 180 bytes after boot.
// Type 'x' in Serial Monitor to trigger another capture.
constexpr uint16_t RAW_CAPTURE_SIZE = 180;
uint8_t rawCapture[RAW_CAPTURE_SIZE] = {};
uint16_t rawCaptureCount = 0;
bool rawCaptureArmed = false;
bool rawCaptureReady = false;

// -------------------------- Radar configuration -----------------------
// RD-03D direct mode-selection command from Ai-Thinker's RD-03D quickstart.
// Note: the RD-03 (without "D") configuration protocol is DIFFERENT.
const uint8_t CMD_MULTI[] = {
  0xFD, 0xFC, 0xFB, 0xFA,
  0x02, 0x00, 0x90, 0x00,
  0x04, 0x03, 0x02, 0x01
};

// A status ACK may be firmware-dependent. We do not require an ACK;
// receiving populated target slots 2 and 3 verifies multi-target output.
void requestMultiTargetMode() {
  radar.write(CMD_MULTI, sizeof(CMD_MULTI));
  radar.flush();
  Serial.println("Requested RD-03D multi-target mode (up to 3 target slots)");
}

// ----------------------------- Decoding -------------------------------
int16_t decodeSignedRadar(uint8_t low, uint8_t high) {
  uint16_t raw = uint16_t(low) | (uint16_t(high) << 8);
  int16_t magnitude = int16_t(raw & 0x7FFF);
  return (raw & 0x8000) ? magnitude : -magnitude;
}

uint16_t decodeUnsignedRadar(uint8_t low, uint8_t high) {
  return uint16_t(low) | (uint16_t(high) << 8);
}

float distanceMeters(const Target &t) {
  const float x = float(t.x) / 1000.0f;
  const float y = float(t.y) / 1000.0f;
  return sqrtf(x * x + y * y);
}

float angleDegrees(const Target &t) {
  return atan2f(float(t.x), float(t.y)) * (180.0f / PI);
}

void decodeTargets(const uint8_t *bytes) {
  for (uint8_t i = 0; i < 3; ++i) {
    const uint8_t offset = 4 + 8 * i;
    Target &t = targets[i];

    // An unused slot is eight zero bytes; do NOT mistake distance=0 for a target.
    t.present = false;
    for (uint8_t j = 0; j < 8; ++j) {
      if (bytes[offset + j] != 0) {
        t.present = true;
        break;
      }
    }

    t.x = decodeSignedRadar(bytes[offset], bytes[offset + 1]);
    t.y = decodeSignedRadar(bytes[offset + 2], bytes[offset + 3]);
    t.radialCms = decodeSignedRadar(bytes[offset + 4], bytes[offset + 5]);
    t.resolutionMm = decodeUnsignedRadar(bytes[offset + 6], bytes[offset + 7]);
  }
}

// ---------------------- Motion (experimental) -------------------------
// Greedy closest-neighbor association over a maximum of three targets.
// This helps with slot reordering but does not guarantee persistent identity.
void updateMotion(uint32_t now) {
  Motion oldMotions[3];
  for (uint8_t i = 0; i < 3; ++i) {
    oldMotions[i] = motions[i];
    motions[i].valid = false;
  }

  uint32_t dtMs = now - previousMotionFrameMs;
  if (havePreviousMotionFrame &&
      dtMs >= MIN_VELOCITY_DT_MS && dtMs <= MAX_VELOCITY_DT_MS) {
    const float dt = float(dtMs) / 1000.0f;
    const float gateM = MAX_ASSOCIATION_SPEED_MPS * dt + ASSOCIATION_POSITION_TOLERANCE_M;
    const float gateSq = gateM * gateM;
    bool currentUsed[3] = {false, false, false};
    bool previousUsed[3] = {false, false, false};

    for (uint8_t assignment = 0; assignment < 3; ++assignment) {
      int bestCurrent = -1, bestPrevious = -1;
      float bestSq = gateSq;
      for (uint8_t i = 0; i < 3; ++i) {
        if (!targets[i].present || currentUsed[i]) continue;
        for (uint8_t j = 0; j < 3; ++j) {
          if (!previousTargets[j].present || previousUsed[j]) continue;
          const float dx = float(targets[i].x - previousTargets[j].x) / 1000.0f;
          const float dy = float(targets[i].y - previousTargets[j].y) / 1000.0f;
          const float sq = dx * dx + dy * dy;
          if (sq <= bestSq) {
            bestSq = sq;
            bestCurrent = i;
            bestPrevious = j;
          }
        }
      }
      if (bestCurrent < 0) break;

      const uint8_t i = (uint8_t)bestCurrent;
      const uint8_t j = (uint8_t)bestPrevious;
      currentUsed[i] = true;
      previousUsed[j] = true;
      const float rawVx = (float(targets[i].x) - float(previousTargets[j].x)) / (1000.0f * dt);
      const float rawVy = (float(targets[i].y) - float(previousTargets[j].y)) / (1000.0f * dt);
      if (oldMotions[j].valid) {
        motions[i].vx = VELOCITY_SMOOTHING_ALPHA * rawVx +
                        (1.0f - VELOCITY_SMOOTHING_ALPHA) * oldMotions[j].vx;
        motions[i].vy = VELOCITY_SMOOTHING_ALPHA * rawVy +
                        (1.0f - VELOCITY_SMOOTHING_ALPHA) * oldMotions[j].vy;
      } else {
        motions[i].vx = rawVx;
        motions[i].vy = rawVy;
      }
      motions[i].valid = true;
    }
  }

  // Frames delivered almost simultaneously may be buffered; don't use them
  // as a new velocity time reference. Position and proximity still update.
  if (!havePreviousMotionFrame || dtMs >= MIN_VELOCITY_DT_MS) {
    for (uint8_t i = 0; i < 3; ++i) previousTargets[i] = targets[i];
    previousMotionFrameMs = now;
    havePreviousMotionFrame = true;
  }
}

// -------------------------- Proximity state ---------------------------
// Two-frame confirmation + hysteresis to reduce alert chatter.
void updateProximity() {
  bool closeCandidate = false;
  bool definitelyOutside = true;
  bool closeRangeUncertain = false;
  float nearestTrusted = 999.0f;
  int nearestSlot = -1;

  for (uint8_t i = 0; i < 3; ++i) {
    if (!targets[i].present) continue;
    const float d = distanceMeters(targets[i]);
    if (d < MIN_TRUSTED_ALERT_DISTANCE_M) {
      closeRangeUncertain = true;
      definitelyOutside = false;
      continue;
    }
    if (d < nearestTrusted) { nearestTrusted = d; nearestSlot = i; }
    if (d <= proximityEnterM) closeCandidate = true;
    if (d < proximityEnterM + PROXIMITY_EXIT_MARGIN_M) definitelyOutside = false;
  }

  if (!proximityActive) {
    exitConfirmCount = 0;
    enterConfirmCount = closeCandidate ? uint8_t(enterConfirmCount < 255 ? enterConfirmCount + 1 : 255) : 0;
    if (enterConfirmCount >= CONFIRM_ENTER_FRAMES) {
      proximityActive = true;
      enterConfirmCount = 0;
      Serial.print("\n>>> PROXIMITY ALERT: target ");
      Serial.print(nearestSlot + 1);
      Serial.print(" approximately ");
      Serial.print(nearestTrusted, 2);
      Serial.println(" m away <<<");
    }
  } else {
    enterConfirmCount = 0;
    exitConfirmCount = definitelyOutside ? uint8_t(exitConfirmCount < 255 ? exitConfirmCount + 1 : 255) : 0;
    if (exitConfirmCount >= CONFIRM_EXIT_FRAMES) {
      proximityActive = false;
      exitConfirmCount = 0;
      Serial.println("<<< PROXIMITY CLEARED (fresh radar measurements) >>>");
    }
  }

  // An ultra-close reading is not considered reliable for a NEW alert.
  // If we were already alerting, it will not by itself clear the alert.
  (void)closeRangeUncertain;
}

const char *radarStatus() {
  if (!everReceivedFrame) return "WAITING FOR FIRST FRAME";
  if (radarStale) return "STALE - PROXIMITY UNKNOWN";
  if (proximityActive) return "PROXIMITY ALERT";
  for (uint8_t i = 0; i < 3; ++i) {
    if (targets[i].present) return "TARGET(S) DETECTED";
  }
  return "FRESH FRAME - NO TARGETS";
}

// -------------------------- Printing ----------------------------------
void printTargets(uint32_t now) {
  if ((uint32_t)(now - lastTargetPrintMs) < TARGET_PRINT_INTERVAL_MS) return;
  lastTargetPrintMs = now;

  uint8_t presentCount = 0;
  for (uint8_t i = 0; i < 3; ++i) if (targets[i].present) ++presentCount;
  if (presentCount == 0) {
    Serial.println("RADAR FRAME: NO TARGETS DETECTED");
    return;
  }

  Serial.print("\n--- RADAR (target count: ");
  Serial.print(presentCount);
  Serial.println(") ---");
  for (uint8_t i = 0; i < 3; ++i) {
    if (!targets[i].present) continue;
    const Target &t = targets[i];
    const float d = distanceMeters(t);
    Serial.print("Target "); Serial.print(i + 1);
    Serial.print(": X="); Serial.print(t.x);
    Serial.print("mm Y="); Serial.print(t.y);
    Serial.print("mm | range="); Serial.print(d, 2);
    Serial.print("m angle="); Serial.print(angleDegrees(t), 1);
    Serial.print("deg | radial="); Serial.print(t.radialCms);
    Serial.println("cm/s");

    if (d < MIN_TRUSTED_ALERT_DISTANCE_M) {
      Serial.println("  NOTE: very close reading; excluded from NEW proximity alerts");
    }
    if (motions[i].valid) {
      Serial.print("  Vx="); Serial.print(motions[i].vx, 2);
      Serial.print("m/s Vy="); Serial.print(motions[i].vy, 2);
      Serial.println("m/s (estimated)");
    } else {
      Serial.println("  Vx/Vy unavailable (insufficient matched frames)");
    }
  }
}

void printHealth(uint32_t now) {
  if ((uint32_t)(now - lastHealthPrintMs) < HEALTH_PRINT_INTERVAL_MS) return;
  lastHealthPrintMs = now;
  Serial.print("[HEALTH] bytes/s=");
  Serial.print(totalBytes - bytesAtLastHealth);
  Serial.print(" frames/s=");
  Serial.print(totalFrames - framesAtLastHealth);
  Serial.print(" badFrames(total)=");
  Serial.print(badFrames);
  Serial.print(" age=");
  if (everReceivedFrame) Serial.print(now - lastFrameMs);
  else Serial.print("n/a");
  Serial.print("ms | ");
  Serial.println(radarStatus());
  bytesAtLastHealth = totalBytes;
  framesAtLastHealth = totalFrames;
}

// ---------------------- Frame parser / processing ---------------------
void processFrame(uint32_t now) {
  ++totalFrames;
  const bool recoveringFromStale = radarStale;
  radarStale = false;
  everReceivedFrame = true;
  lastFrameMs = now;
  if (recoveringFromStale) {
    havePreviousMotionFrame = false;
    enterConfirmCount = 0;
    exitConfirmCount = 0;
    Serial.println("RADAR STREAM RESUMED");
  }

  decodeTargets(frame);
  updateMotion(now);
  updateProximity();
  printTargets(now);
}

// Keep only the portion of the partial buffer that could start a frame.
// This recovers if the UART stream loses bytes mid-frame.
void resyncFrameBuffer() {
  while (frameIndex >= 4) {
    bool headerOK = true;
    for (uint8_t i = 0; i < 4; ++i) {
      if (frame[i] != FRAME_HEADER[i]) {
        headerOK = false;
        break;
      }
    }
    if (headerOK) break;
    for (uint8_t i = 1; i < frameIndex; ++i) frame[i - 1] = frame[i];
    --frameIndex;
  }
}

void parseByte(uint8_t b, uint32_t now) {
  if (frameIndex != 0 &&
      (uint32_t)(now - lastPartialByteMs) > PARTIAL_FRAME_TIMEOUT_MS) {
    ++badFrames;    // Partial frame timed out
    frameIndex = 0;
  }
  lastPartialByteMs = now;

  if (frameIndex >= FRAME_LENGTH) frameIndex = 0; // Defensive bound
  frame[frameIndex++] = b;
  resyncFrameBuffer();

  if (frameIndex == FRAME_LENGTH) {
    if (frame[28] == 0x55 && frame[29] == 0xCC) {
      processFrame(now);
      frameIndex = 0;
    } else {
      ++badFrames;
      // A new AA FF 03 00 could begin inside a damaged frame.
      for (uint8_t i = 1; i < FRAME_LENGTH; ++i) frame[i - 1] = frame[i];
      frameIndex = FRAME_LENGTH - 1;
      resyncFrameBuffer();
    }
  }
}

// ---------------------------- Host input ------------------------------
void handleHostCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '+' || c == '-') {
      const float step = (c == '+') ? 0.25f : -0.25f;
      proximityEnterM = constrain(proximityEnterM + step, 0.50f, 4.0f);
      enterConfirmCount = 0;
      exitConfirmCount = 0;
      Serial.print("NEW proximity ENTER threshold: ");
      Serial.print(proximityEnterM, 2);
      Serial.println(" m");
    } else if (c == 'x' || c == 'X') {
      if (rawCaptureArmed || rawCaptureReady) {
        Serial.println("Raw capture already in progress.");
      } else {
        rawCaptureCount = 0;
        rawCaptureArmed = true;
        Serial.println("RAW CAPTURE ARMED: collecting next 180 radar UART bytes...");
      }
    } else if (c == 'h' || c == 'H' || c == '?') {
      Serial.println("Commands: +/- adjust radius; x capture 180 raw UART bytes; h help");
    }
  }
}

// --------------------------- Arduino setup ----------------------------
void setup() {
  Serial.begin(PC_BAUD);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  delay(1000);
  Serial.println("\nRD-03D V2 Spatial Awareness Prototype");

  radar.setRxBufferSize(2048);
  radar.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(400);
  requestMultiTargetMode();
  delay(100);
  while (radar.available() > 0) radar.read(); // Discard startup bytes

  // Arm capture after draining startup response bytes.
  // It completes on the next 180 incoming radar bytes, even if intermittent.
  rawCaptureCount = 0;
  rawCaptureReady = false;
  rawCaptureArmed = true;

  Serial.println("UART online. Waiting for tracking packets...");
  Serial.println("AUTO RAW CAPTURE ARMED: next 180 radar bytes will print as hex");
  Serial.println("LED ON = confirmed near target; OFF = no confirmed near target / unknown");
  Serial.println("Serial Monitor: 115200 baud; '+'/'-' alert radius; 'x' another hex capture");
}

// ---------------------------- Arduino loop ----------------------------
void loop() {
  // Process incoming radar data quickly; avoid serial printing for every byte.
  uint16_t processed = 0;
  while (radar.available() > 0 && processed < 512) {
    const uint8_t b = (uint8_t)radar.read();
    ++processed;
    ++totalBytes;
    if (rawCaptureArmed) {
      rawCapture[rawCaptureCount++] = b;
      if (rawCaptureCount >= RAW_CAPTURE_SIZE) {
        rawCaptureArmed = false;
        rawCaptureReady = true;
      }
    }
    parseByte(b, millis());
  }

  handleHostCommands();

  // Print after capture, never per UART byte. May start mid-frame.
  if (rawCaptureReady) {
    rawCaptureReady = false;
    Serial.println("\n=== RAW RD-03D UART (180 bytes; hex) ===");
    for (uint16_t i = 0; i < RAW_CAPTURE_SIZE; ++i) {
      if (i % 16 == 0) {
        if (i != 0) Serial.println();
        Serial.print(i);
        Serial.print(": ");
      }
      if (rawCapture[i] < 0x10) Serial.print('0');
      Serial.print(rawCapture[i], HEX);
      Serial.print(' ');
    }
    Serial.println("\n=== END RAW UART CAPTURE ===");
  }

  const uint32_t now = millis();

  if (everReceivedFrame && !radarStale &&
      (uint32_t)(now - lastFrameMs) > RADAR_STALE_TIMEOUT_MS) {
    radarStale = true;
    proximityActive = false;
    havePreviousMotionFrame = false;
    enterConfirmCount = 0;
    exitConfirmCount = 0;
    for (uint8_t i = 0; i < 3; ++i) motions[i].valid = false;
    Serial.println("!!! RADAR STALE: no recent frames; proximity UNKNOWN !!!");
  }

  // LED indicates a confirmed proximity alert; never implies that stale is safe.
  digitalWrite(LED_PIN, (!radarStale && proximityActive) ? HIGH : LOW);
  printHealth(now); // Prints even if the radar stops transmitting entirely.
}