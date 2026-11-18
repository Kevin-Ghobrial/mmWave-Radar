/*
  Neck-warmer collision-awareness prototype - RD-03D V2
  ESP32 Dev Module, Arduino-ESP32 core 3.x.

  Radar: Ai-Thinker RD-03D V2
    5V -> stable 5V supply; GND -> common GND
    TX -> GPIO16 (ESP32 RX2); RX -> GPIO17 (ESP32 TX2)
  USB Serial Monitor: 115200 baud; radar UART: 256000 baud.

  Neck-warmer mounting: radar and future IMU should be fixed to the same
  rigid front panel, with the radar antenna facing forward. Soft fabric
  movement can change sensor orientation; secure the sensor mechanically.

  This version predicts possible collision geometry for bench testing.
  IMU yaw input is deliberately disabled, and motor GPIO output is not
  enabled. This is NOT a safety device.
*/
#include <Arduino.h>
#include "RadarProtocol.h"
#include "TargetTracker.h"
#include "CollisionPredictor.h"
#include "HapticController.h"

constexpr int RADAR_RX_PIN = 16;
constexpr int RADAR_TX_PIN = 17;
constexpr uint32_t RADAR_BAUD = 256000;
constexpr uint32_t PC_BAUD = 115200;
constexpr uint32_t HEALTH_INTERVAL_MS = 1000;
constexpr uint32_t TARGET_INTERVAL_MS = 250;
constexpr uint32_t STALE_TIMEOUT_MS = 1200;

HardwareSerial radarSerial(2);
RadarProtocol radarProtocol;
TargetTracker targetTracker;
CollisionPredictor collisionPredictor;
HapticController hapticController;

RadarDetection detections[kMaxRadarTargets] = {};
TrackedTarget tracks[kMaxRadarTargets] = {};
uint32_t lastHealthMs = 0;
uint32_t lastTargetMs = 0;
bool hadFreshRadar = false;

void printEstimate(const TrackedTarget &track,
                   const CollisionEstimate &estimate,
                   const HapticCommand &haptic) {
  Serial.print("TRACK id=");
  Serial.print(track.id);
  Serial.print(" x=");
  Serial.print(track.xM, 2);
  Serial.print("m y=");
  Serial.print(track.yM, 2);
  Serial.print("m vx=");
  Serial.print(track.vxMps, 2);
  Serial.print("m/s vy=");
  Serial.print(track.vyMps, 2);
  Serial.print("m/s | ");

  if (!estimate.valid) {
    Serial.println("PREDICTION=UNAVAILABLE (need matched time-separated frames)");
    return;
  }

  Serial.print("range=");
  Serial.print(estimate.rangeM, 2);
  Serial.print("m tcpa=");
  Serial.print(estimate.timeToClosestApproachS, 2);
  Serial.print("s dCPA=");
  Serial.print(estimate.closestApproachM, 2);
  Serial.print("m closing=");
  Serial.print(estimate.closingSpeedMps, 2);
  Serial.print("m/s risk=");
  Serial.print(collisionRiskName(estimate.risk));
  Serial.print(" direction=");
  Serial.print(threatDirectionName(estimate.direction));
  Serial.print(" haptic_preview=");
  Serial.print(haptic.active ? "ON " : "OFF ");
  Serial.print("intensity=");
  Serial.println(haptic.intensity);
}

void setup() {
  Serial.begin(PC_BAUD);
  delay(500);
  Serial.println("\nNeck-warmer collision prediction prototype v0.2");
  Serial.println("Motor output DISABLED. IMU compensation DISABLED.");
  radarProtocol.begin(radarSerial, RADAR_RX_PIN, RADAR_TX_PIN, RADAR_BAUD);
  Serial.println("Radar UART initialized; waiting for valid frames.");
}

void loop() {
  const uint32_t now = millis();
  const bool gotFrame = radarProtocol.poll(now, detections);

  if (gotFrame) {
    hadFreshRadar = true;
    targetTracker.update(detections, now, tracks);

    if ((uint32_t)(now - lastTargetMs) >= TARGET_INTERVAL_MS) {
      lastTargetMs = now;
      for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
        if (!tracks[i].present) continue;

        // Neck-warmer yaw compensation is not wired until an IMU model,
        // axis convention, and calibration are known.
        const CollisionEstimate estimate =
            collisionPredictor.evaluate(tracks[i], 0.0f, false);
        const HapticCommand haptic =
            hapticController.makePreview(estimate, true);
        printEstimate(tracks[i], estimate, haptic);
      }
    }
  }

  if (radarProtocol.isStale(now)) {
    if (hadFreshRadar) {
      Serial.println("RADAR STALE: state UNKNOWN; no haptic preview permitted.");
      hadFreshRadar = false;
      targetTracker.reset();
    }
  }

  if ((uint32_t)(now - lastHealthMs) >= HEALTH_INTERVAL_MS) {
    lastHealthMs = now;
    const RadarProtocolStats &s = radarProtocol.stats();
    Serial.print("[HEALTH] bytes=");
    Serial.print(s.bytesReceived);
    Serial.print(" frames=");
    Serial.print(s.validFrames);
    Serial.print(" badFrames=");
    Serial.print(s.badFrames);
    Serial.print(" ageMs=");
    if (s.everReceivedFrame) Serial.print(now - s.lastFrameMs);
    else Serial.print("n/a");
    Serial.println(radarProtocol.isStale(now) ? " | UNKNOWN/STALE" : " | FRESH");
  }
}
