#pragma once

#include "RadarTypes.h"

struct CollisionConfig {
  float predictionHorizonS = 3.0f;
  float warningClearanceM = 0.80f;
  float bodyClearanceM = 0.55f;
  float criticalClearanceM = 0.35f;
  float highRiskTtcS = 1.50f;
  float criticalTtcS = 0.75f;
  float minimumClosingSpeedMps = 0.10f;
};

class CollisionPredictor {
public:
  explicit CollisionPredictor(const CollisionConfig &config = CollisionConfig())
      : config_(config) {}

  // Position and velocity are in the radar's local frame. If yawRateValid is
  // true, yawRateRadS must use positive counter-clockwise rotation viewed from
  // above. The correction removes apparent target motion caused by sensor yaw.
  CollisionEstimate evaluate(const TrackedTarget &target,
                              float yawRateRadS = 0.0f,
                              bool yawRateValid = false) const;

private:
  CollisionConfig config_;

  static ThreatDirection directionFromPosition(float xM, float yM);
};
