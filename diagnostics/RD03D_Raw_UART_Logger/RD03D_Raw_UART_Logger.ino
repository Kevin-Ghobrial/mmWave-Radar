/*
  RD-03D V2 — Raw UART capture + traffic/gap diagnostic

  PURPOSE:
    Detect radar/serial interruptions and capture exact received UART bytes.
    This is a diagnostic *alternative* to the main proximity-alert sketch.

  Unlike a full-speed continuous hex dump, this uses 115200 baud for the
  computer Serial Monitor. At this speed, a permanent hex dump could overflow
  the USB/Serial link, so we capture one bounded, lossless-to-RAM window at
  a time while measuring overall UART traffic between captures.

  Wiring:
    RD-03D 5V -> stable 5V supply (common ground)
    RD-03D GND -> ESP32 GND
    RD-03D TX -> ESP32 GPIO16 (RX2)
    RD-03D RX -> ESP32 GPIO17 (TX2)
  Open Serial Monitor at 115200 baud.
  Radar serial is independently configured at 256000 baud.

  Use:
    - Power on: first 2048 received radar bytes are captured automatically.
    - Type x and send: capture another 2048 bytes while moving nearby.
    - If the radar is silent, HEALTH lines continue.
    - Send complete CAPTURE and HEALTH sections for analysis.

  The captured bytes are processed sensor UART output, not radar RF/IQ data.
  Capture timestamps mark ESP32 reads; not precise wire-level timestamps.
*/
#include <Arduino.h>
#include <HardwareSerial.h>

constexpr uint32_t HOST_BAUD = 115200;
constexpr uint32_t RADAR_BAUD = 256000;
constexpr int RADAR_RX_PIN = 16;
constexpr int RADAR_TX_PIN = 17;

constexpr uint32_t HEALTH_EVERY_MS = 1000;
constexpr uint32_t LONG_GAP_US = 1000000;
constexpr size_t CAPTURE_SIZE = 2048;

HardwareSerial radar(2);
uint8_t captured[CAPTURE_SIZE] = {};
size_t capturedCount = 0;
bool capturing = false;
bool captureReady = false;
uint32_t captureStartUs = 0;
uint32_t captureLastUs = 0;
uint32_t captureNumber = 0;

uint32_t totalBytes = 0;
uint32_t bytesThisPeriod = 0;
uint32_t lastHealthMs = 0;
uint32_t lastByteUs = 0;
uint32_t maxQueuedBytes = 0;
bool seenAnyByte = false;

const uint8_t CMD_MULTI[] = {
  0xFD, 0xFC, 0xFB, 0xFA,
  0x02, 0x00, 0x90, 0x00,
  0x04, 0x03, 0x02, 0x01
};

void beginCapture() {
  capturedCount = 0;
  captureStartUs = 0;
  captureLastUs = 0;
  capturing = true;
  captureReady = false;
  ++captureNumber;
  Serial.print("CAPTURE_ARMED number=");
  Serial.print(captureNumber);
  Serial.print(" bytes=");
  Serial.println(CAPTURE_SIZE);
}

void printCapture() {
  if (!captureReady) return;
  captureReady = false;

  Serial.print("=== BEGIN RAW UART CAPTURE #");
  Serial.print(captureNumber);
  Serial.print(" count=");
  Serial.print(capturedCount);
  Serial.print(" start_us=");
  Serial.print(captureStartUs);
  Serial.print(" end_us=");
  Serial.print(captureLastUs);
  Serial.println(" ===");

  for (size_t i = 0; i < capturedCount; i += 32) {
    Serial.print("RAW ");
    Serial.print(i);
    Serial.print(": ");
    const size_t end = (i + 32 < capturedCount) ? i + 32 : capturedCount;
    for (size_t j = i; j < end; ++j) {
      if (captured[j] < 0x10) Serial.print('0');
      Serial.print(captured[j], HEX);
      Serial.print(' ');
    }
    Serial.println();
  }
  Serial.println("=== END RAW UART CAPTURE ===");
}

void setup() {
  Serial.begin(HOST_BAUD);
  delay(800);

  radar.setRxBufferSize(16384);
  radar.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(100);

  Serial.println();
  Serial.println("=== RD-03D RAW UART DIAGNOSTIC ===");
  Serial.println("HOST=115200 RADAR=256000 RX=GPIO16 TX=GPIO17");
  Serial.println("Capture: 2048 bytes after boot; x starts another capture.");
  Serial.println("HEALTH continues even when the radar is silent.");
  Serial.println("NOTE: raw capture is a bounded sample, NOT an unbroken dump.");

  radar.write(CMD_MULTI, sizeof(CMD_MULTI));
  radar.flush();
  Serial.println("EVENT sent RD-03D multi-target mode command");

  lastHealthMs = millis();
  beginCapture();
}

void loop() {
  // Host command: rearm capture without rebooting the ESP32.
  while (Serial.available()) {
    const char command = (char)Serial.read();
    if (command == 'x' || command == 'X') {
      if (capturing || captureReady) {
        Serial.println("Capture in progress; wait for END RAW UART CAPTURE");
      } else {
        beginCapture();
      }
    }
  }

  const uint32_t queued = (uint32_t)radar.available();
  if (queued > maxQueuedBytes) maxQueuedBytes = queued;

  // Read radar bytes as quickly as possible; avoid printing per byte.
  size_t processed = 0;
  while (radar.available() > 0 && processed < 2048) {
    const uint8_t b = (uint8_t)radar.read();
    const uint32_t nowUs = micros();
    ++processed;
    ++totalBytes;
    ++bytesThisPeriod;

    if (seenAnyByte && (uint32_t)(nowUs - lastByteUs) > LONG_GAP_US) {
      Serial.print("LONG_GAP_MS=");
      Serial.println((uint32_t)(nowUs - lastByteUs) / 1000);
    }
    seenAnyByte = true;
    lastByteUs = nowUs;

    if (capturing) {
      if (capturedCount == 0) captureStartUs = nowUs;
      captured[capturedCount++] = b;
      captureLastUs = nowUs;
      if (capturedCount == CAPTURE_SIZE) {
        capturing = false;
        captureReady = true;
      }
    }
  }

  // Printing is deliberately separate from byte ingestion. The ESP32 UART
  // RX driver buffers traffic while the bounded dump is printed.
  if (captureReady) printCapture();

  const uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastHealthMs) >= HEALTH_EVERY_MS) {
    const uint32_t durationMs = nowMs - lastHealthMs;
    lastHealthMs = nowMs;
    Serial.print("HEALTH t_ms=");
    Serial.print(nowMs);
    Serial.print(" rx_bytes=");
    Serial.print(bytesThisPeriod);
    Serial.print(" interval_ms=");
    Serial.print(durationMs);
    Serial.print(" total_bytes=");
    Serial.print(totalBytes);
    Serial.print(" last_rx_age_ms=");
    if (seenAnyByte) Serial.print((uint32_t)(micros() - lastByteUs) / 1000);
    else Serial.print("never");
    Serial.print(" max_queued=");
    Serial.print(maxQueuedBytes);
    Serial.print(" capture=");
    if (capturing) Serial.print("in_progress");
    else Serial.print("idle");
    Serial.println();
    bytesThisPeriod = 0;
    maxQueuedBytes = 0;
  }
}
