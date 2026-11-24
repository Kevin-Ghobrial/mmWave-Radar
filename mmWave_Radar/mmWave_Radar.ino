/*
  Spidey Sense - RD-03D V2 + one front haptic motor
  Board: ESP32 Dev Module, Arduino-ESP32 core 3.x

  RADAR (Ai-Thinker RD-03D V2):
    Radar 5V  -> stable regulated 5V supply
    Radar GND -> ESP32 common GND
    Radar TX  -> ESP32 GPIO16 (UART2 RX)
    Radar RX  -> ESP32 GPIO17 (UART2 TX)

  HAPTICS:
    ESP32 GPIO21 (SDA) -> TCA9548A SDA
    ESP32 GPIO22 (SCL) -> TCA9548A SCL
    ESP32 3V3           -> TCA9548A VIN and DRV2605L VIN
    ESP32 GND           -> TCA9548A GND and DRV2605L GND
    TCA9548A SD0        -> front DRV2605L SDA
    TCA9548A SC0        -> front DRV2605L SCL
    Front motor         -> front DRV2605L motor output pads

  This first integration drives ONLY the front motor (MUX channel 0).
  It fires once when a front-facing collision-risk estimate becomes active,
  then rearms after the front threat has been absent for 1 second.

  Bench prototype only. Radar sign conventions, thresholds, mounting,
  and collision estimates require validation. This is NOT a safety device.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_DRV2605.h>

#include "RadarProtocol.h"
#include "TargetTracker.h"
#include "CollisionPredictor.h"
#include "HapticController.h"

constexpr int RADAR_RX_PIN = 16;
constexpr int RADAR_TX_PIN = 17;
constexpr uint32_t RADAR_BAUD = 256000;
constexpr uint32_t PC_BAUD = 115200;

constexpr int I2C_SDA_PIN = 21;
constexpr int I2C_SCL_PIN = 22;
constexpr uint8_t TCA9548A_ADDRESS = 0x70;
constexpr uint8_t FRONT_MUX_CHANNEL = 0;

constexpr uint32_t HEALTH_INTERVAL_MS = 1000;
constexpr uint32_t TARGET_INTERVAL_MS = 100;
constexpr uint32_t FRONT_THREAT_REARM_MS = 1000;
constexpr uint32_t MOTOR_PULSE_STOP_MS = 900;

HardwareSerial radarSerial(2);
RadarProtocol radarProtocol;
TargetTracker targetTracker;
CollisionPredictor collisionPredictor;
HapticController hapticController;
Adafruit_DRV2605 frontMotor;

RadarDetection detections[kMaxRadarTargets] = {};
TrackedTarget tracks[kMaxRadarTargets] = {};

uint32_t lastHealthMs = 0;
uint32_t lastTargetMs = 0;
uint32_t lastFrontThreatMs = 0;
uint32_t motorPulseStopAtMs = 0;

bool hadFreshRadar = false;
bool hapticsReady = false;
bool frontThreatLatched = false;
bool motorPulseRunning = false;

bool selectMuxChannel(uint8_t channel) {
  if (channel > 7) return false;

  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(uint8_t(1U << channel));
  return Wire.endTransmission() == 0;
}

bool initializeFrontHaptics() {
  if (!selectMuxChannel(FRONT_MUX_CHANNEL)) {
    Serial.println("[HAPTIC] ERROR: Cannot select TCA9548A channel 0.");
    return false;
  }

  if (!frontMotor.begin(&Wire)) {
    Serial.println("[HAPTIC] ERROR: DRV2605L not detected on channel 0.");
    return false;
  }

  frontMotor.selectLibrary(1); // ERM vibration motor library
  frontMotor.setMode(DRV2605_MODE_INTTRIG);

  // Deselect all downstream I2C channels when idle.
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(0);
  Wire.endTransmission();

  Serial.println("[HAPTIC] Front DRV2605L ready on MUX channel 0.");
  return true;
}

void triggerFrontMotor(uint32_t nowMs) {
  if (!hapticsReady) {
    Serial.println("[HAPTIC] Front threat detected, but haptic hardware is unavailable.");
    return;
  }

  if (!selectMuxChannel(FRONT_MUX_CHANNEL)) {
    Serial.println("[HAPTIC] ERROR: Failed to select front motor channel.");
    return;
  }

  // Effect 15 is the alert effect used in the successful standalone motor test.
  frontMotor.setWaveform(0, 15);
  frontMotor.setWaveform(1, 0);
  frontMotor.go();

  motorPulseRunning = true;
  motorPulseStopAtMs = nowMs + MOTOR_PULSE_STOP_MS;
  Serial.println("[HAPTIC] FRONT COLLISION RISK: motor pulse started.");
}

void serviceMotorPulse(uint32_t nowMs) {
  if (!motorPulseRunning ||
      (int32_t)(nowMs - motorPulseStopAtMs) < 0) {
    return;
  }

  if (hapticsReady && selectMuxChannel(FRONT_MUX_CHANNEL)) {
    frontMotor.stop();
  }

  motorPulseRunning = false;
  Serial.println("[HAPTIC] Front motor pulse stopped.");
}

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
  Serial.print(" haptic_decision=");
  Serial.println(haptic.active ? "ACTIVE" : "INACTIVE");
}

void setup() {
  Serial.begin(PC_BAUD);
  delay(500);

  Serial.println("\nSpidey Sense: radar + front haptic integration");
  Serial.println("Front motor: MUX channel 0. Side/rear motors are not enabled.");
  Serial.println("IMU compensation remains disabled.");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  hapticsReady = initializeFrontHaptics();

  radarProtocol.begin(radarSerial, RADAR_RX_PIN, RADAR_TX_PIN, RADAR_BAUD);
  Serial.println("[RADAR] UART2 initialized; waiting for valid RD-03D V2 frames.");
}

void loop() {
  const uint32_t now = millis();

  serviceMotorPulse(now);

  const bool gotFrame = radarProtocol.poll(now, detections);

  if (gotFrame) {
    hadFreshRadar = true;
    targetTracker.update(detections, now, tracks);

    if ((uint32_t)(now - lastTargetMs) >= TARGET_INTERVAL_MS) {
      lastTargetMs = now;
      bool frontThreatThisFrame = false;

      for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
        if (!tracks[i].present) continue;

        // IMU compensation is intentionally disabled until calibrated.
        const CollisionEstimate estimate =
            collisionPredictor.evaluate(tracks[i], 0.0f, false);
        const HapticCommand haptic =
            hapticController.makePreview(estimate, true);

        printEstimate(tracks[i], estimate, haptic);

        // This prototype has only the front motor connected.
        if (haptic.active && haptic.direction == ThreatDirection::FRONT) {
          frontThreatThisFrame = true;
        }
      }

      if (frontThreatThisFrame) {
        lastFrontThreatMs = now;

        // One pulse per threat event; do not buzz continuously every radar frame.
        if (!frontThreatLatched) {
          frontThreatLatched = true;
          triggerFrontMotor(now);
        }
      } else if (frontThreatLatched &&
                 (uint32_t)(now - lastFrontThreatMs) >= FRONT_THREAT_REARM_MS) {
        frontThreatLatched = false;
        Serial.println("[HAPTIC] Front threat cleared; motor trigger rearmed.");
      }
    }
  }

  if (radarProtocol.isStale(now)) {
    if (hadFreshRadar) {
      Serial.println("[RADAR] STALE: state UNKNOWN; no new haptic alert permitted.");
      hadFreshRadar = false;
      targetTracker.reset();
      frontThreatLatched = false;
      lastFrontThreatMs = 0;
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
    Serial.print(" radar=");
    Serial.print(radarProtocol.isStale(now) ? "UNKNOWN/STALE" : "FRESH");
    Serial.print(" haptics=");
    Serial.println(hapticsReady ? "READY" : "UNAVAILABLE");
  }
}
