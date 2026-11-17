/*
  RD-03D V2 — RAW UART diagnostic logger (NO packet parsing)

  Purpose:
    Record every byte ESP32 receives on the radar UART in hexadecimal.
    The log can be analyzed offline to separate:
      1) periods with no UART bytes,
      2) bytes received that don't match expected tracking packet format,
      3) healthy tracking packet sequences.

  Hardware: ESP32 Dev Module (Arduino-ESP32 core 3.x)
    RD-03D V2 5V  -> stable 5V supply
    RD-03D V2 GND -> ESP32 GND
    RD-03D V2 TX  -> ESP32 GPIO16 (RX2)
    RD-03D V2 RX  -> ESP32 GPIO17 (TX2)

  IMPORTANT: Set PC Serial Monitor baud to 921600 (NOT 115200).
  Radar UART stays at 256000 baud.

  This observes the sensor's processed UART output, NOT raw radar RF/IQ samples.
  Software timestamps mark when ESP32 reads bytes; they are not precise
  individual wire-level arrival timestamps.

  Run 45-90 seconds and paste/upload the entire output.
*/

#include <Arduino.h>
#include <HardwareSerial.h>

constexpr uint32_t HOST_BAUD = 921600;
constexpr uint32_t RADAR_BAUD = 256000;
constexpr int RADAR_RX_PIN = 16;
constexpr int RADAR_TX_PIN = 17;

constexpr uint16_t HEX_CHUNK_SIZE = 64;
constexpr uint32_t CHUNK_IDLE_US = 20000;       // Print partial chunk after 20 ms without new data
constexpr uint32_t LONG_GAP_US = 1000000;       // Report resumed raw UART after > 1 sec without bytes
constexpr uint32_t HEALTH_EVERY_MS = 1000;

HardwareSerial radar(2);

uint8_t chunk[HEX_CHUNK_SIZE] = {};
uint16_t chunkCount = 0;
uint32_t chunkStartUs = 0;
uint32_t chunkLastUs = 0;

uint32_t lastByteUs = 0;
bool seenAnyByte = false;
uint32_t totalBytes = 0;
uint32_t bytesThisPeriod = 0;
uint32_t lastHealthMs = 0;
uint32_t maxQueuedBytes = 0;

// Same multi-target-mode request as the main project sketch.
// The raw logger does not silently discard any radar responses.
const uint8_t CMD_MULTI[] = {
  0xFD, 0xFC, 0xFB, 0xFA,
  0x02, 0x00, 0x90, 0x00,
  0x04, 0x03, 0x02, 0x01
};

void printChunk() {
  if (chunkCount == 0) return;

  Serial.print("RAW start_us=");
  Serial.print(chunkStartUs);
  Serial.print(" end_us=");
  Serial.print(chunkLastUs);
  Serial.print(" count=");
  Serial.print(chunkCount);
  Serial.print(" hex=");

  for (uint16_t i = 0; i < chunkCount; ++i) {
    if (chunk[i] < 0x10) Serial.print('0');
    Serial.print(chunk[i], HEX);
    if (i + 1 < chunkCount) Serial.print(' ');
  }
  Serial.println();
  chunkCount = 0;
}

void setup() {
  Serial.begin(HOST_BAUD);
  delay(800);

  // Increase the UART driver's RX buffer to tolerate bursts while printing.
  radar.setRxBufferSize(16384);
  radar.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(100);

  Serial.println();
  Serial.println("=== RD-03D RAW UART LOGGER (NO TARGET DECODING) ===");
  Serial.println("HOST=921600 RADAR=256000 RX=GPIO16 TX=GPIO17");
  Serial.println("Each RAW line contains all bytes received, in order.");
  Serial.println("LONG_GAP indicates >1 s since the previous received UART byte.");
  Serial.println("HEALTH reports bytes/s, total bytes, receive-age, and max UART queue.");
  Serial.println("=== START RAW CAPTURE ===");

  radar.write(CMD_MULTI, sizeof(CMD_MULTI));
  radar.flush();
  Serial.println("EVENT sent RD-03D multi-target mode command");
  lastHealthMs = millis();
}

void loop() {
  const uint32_t pending = (uint32_t)radar.available();
  if (pending > maxQueuedBytes) maxQueuedBytes = pending;

  uint16_t processed = 0;
  while (radar.available() > 0 && processed < 2048) {
    const uint8_t b = (uint8_t)radar.read();
    const uint32_t t = micros();
    ++processed;
    ++totalBytes;
    ++bytesThisPeriod;

    // Flush the preceding chunk first so gap events never reorder bytes.
    if (seenAnyByte && (uint32_t)(t - lastByteUs) > LONG_GAP_US) {
      printChunk();
      Serial.print("LONG_GAP us=");
      Serial.print((uint32_t)(t - lastByteUs));
      Serial.print(" new_byte_at_us=");
      Serial.println(t);
    } else if (chunkCount != 0 && (uint32_t)(t - chunkLastUs) >= CHUNK_IDLE_US) {
      printChunk();
    }

    if (chunkCount == 0) chunkStartUs = t;
    chunk[chunkCount++] = b;
    chunkLastUs = t;
    lastByteUs = t;
    seenAnyByte = true;

    if (chunkCount == HEX_CHUNK_SIZE) printChunk();
  }

  // Ensure the most recent short burst is visible, even with no later bytes.
  if (chunkCount != 0 && (uint32_t)(micros() - chunkLastUs) >= CHUNK_IDLE_US) {
    printChunk();
  }

  const uint32_t now = millis();
  if ((uint32_t)(now - lastHealthMs) >= HEALTH_EVERY_MS) {
    const uint32_t elapsed = now - lastHealthMs;
    lastHealthMs = now;

    Serial.print("HEALTH t_ms=");
    Serial.print(now);
    Serial.print(" bytes_per_interval=");
    Serial.print(bytesThisPeriod);
    Serial.print(" interval_ms=");
    Serial.print(elapsed);
    Serial.print(" total_bytes=");
    Serial.print(totalBytes);
    Serial.print(" last_rx_age_ms=");
    if (seenAnyByte) Serial.print((uint32_t)((micros() - lastByteUs) / 1000));
    else Serial.print("never");
    Serial.print(" max_queued=");
    Serial.println(maxQueuedBytes);

    bytesThisPeriod = 0;
    maxQueuedBytes = 0;
  }
}
