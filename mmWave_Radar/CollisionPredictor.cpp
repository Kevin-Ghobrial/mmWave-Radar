#include "CollisionPredictor.h"

#include <math.h>

ThreatDirection CollisionPredictor::directionFromPosition(float xM,
                                                            float yM) {
  // Coordinate convention inherited from the original sketch:
  // +X is right, +Y is forward; angle = atan2(X, Y).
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

  // In a rotating sensor frame:
  // v_world-relative-in-current-frame = r_dot_sensor + omega_z x r.
  // With x-right/y-forward coordinates this is:
  // vx_corrected = vx_measured - omega_z * y
  // vy_corrected = vy_measured + omega_z * x
  // The IMU axis/sign must be calibrated before enabling this input.
  if (yawRateValid) {
    vx -= yawRateRadS * y;
    vy += yawRateRadS * x;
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
  const float closestDistance =
      sqrtf(closestX * closestX + closestY * closestY);
  result.closestApproachM = closestDistance;
  result.valid = true;

  if (result.closingSpeedMps < config_.minimumClosingSpeedMps) {
    result.risk = CollisionRisk::NONE;
  } else if (closestDistance <= config_.criticalClearanceM &&
             tcpa <= config_.criticalTtcS) {
    result.risk = CollisionRisk::CRITICAL;
  } else if (closestDistance <= config_.bodyClearanceM &&
             tcpa <= config_.highRiskTtcS) {
    result.risk = CollisionRisk::HIGH;
  } else if (closestDistance <= config_.warningClearanceM) {
    result.risk = CollisionRisk::MODERATE;
  }

  return result;
}
