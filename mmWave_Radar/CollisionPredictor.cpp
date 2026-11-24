#include "CollisionPredictor.h"
#include <math.h>

ThreatDirection CollisionPredictor::directionFromPosition(float xM, float yM) {
  // RD-03D prototype convention: +X = right, +Y = forward.
  const float angleDeg = atan2f(xM, yM) * (180.0f / 3.14159265358979323846f);
  const float absAngle = fabsf(angleDeg);
  if (absAngle < 45.0f) return ThreatDirection::FRONT;
  if (absAngle >= 135.0f) return ThreatDirection::REAR;
  return angleDeg >= 0.0f ? ThreatDirection::RIGHT : ThreatDirection::LEFT;
}

CollisionEstimate CollisionPredictor::evaluate(const TrackedTarget &target,
                                                float yawRateRadS,
                                                bool yawRateValid) const {
  CollisionEstimate result;
  result.targetId = target.id;
  result.motionCompensated = yawRateValid;
  if (!target.present || !target.velocityValid) return result;

  const float x = target.xM;
  const float y = target.yM;
  float vx = target.vxMps;
  float vy = target.vyMps;
  result.rangeM = sqrtf(x * x + y * y);
  result.direction = directionFromPosition(x, y);
  if (result.rangeM < 0.05f) return result;

  // Local-frame coordinates: +X right, +Y forward. Positive yaw rate is
  // defined here as clockwise when viewed from above (a right turn).
  // For a stationary world target, apparent local velocity is
  // (-omega*y, +omega*x). Add the inverse frame-rotation term to remove it.
  // Calibrate IMU sign/axis before enabling yawRateValid in the application.
  if (yawRateValid) {
    vx += yawRateRadS * y;
    vy -= yawRateRadS * x;
  }

  const float speedSq = vx * vx + vy * vy;
  if (speedSq < 0.0025f) return result;

  const float dot = x * vx + y * vy;
  result.closingSpeedMps = -dot / result.rangeM;
  const float tcpa = -dot / speedSq;
  result.timeToClosestApproachS = tcpa;

  if (tcpa <= 0.0f || tcpa > config_.predictionHorizonS) {
    result.valid = true;
    result.closestApproachM = result.rangeM;
    return result;
  }

  const float closestX = x + vx * tcpa;
  const float closestY = y + vy * tcpa;
  result.closestApproachM = sqrtf(closestX * closestX + closestY * closestY);
  result.valid = true;

  if (result.closingSpeedMps < config_.minimumClosingSpeedMps) {
    result.risk = CollisionRisk::NONE;
  } else if (result.closestApproachM <= config_.criticalClearanceM &&
             tcpa <= config_.criticalTtcS) {
    result.risk = CollisionRisk::CRITICAL;
  } else if (result.closestApproachM <= config_.bodyClearanceM &&
             tcpa <= config_.highRiskTtcS) {
    result.risk = CollisionRisk::HIGH_RISK;
  } else if (result.closestApproachM <= config_.warningClearanceM) {
    result.risk = CollisionRisk::MODERATE;
  }
  return result;
}
