#pragma once

#include <stdint.h>

// The RD-03D V2 reports at most three target slots per frame.
constexpr uint8_t kMaxRadarTargets = 3;

struct RadarDetection {
  int16_t xMm = 0;
  int16_t yMm = 0;
  int16_t radialVelocityCms = 0; // Preserved for diagnostics; sign is not yet validated.
  uint16_t resolutionMm = 0;     // Radar-reported resolution, NOT target range.
  bool present = false;
};

struct TrackedTarget {
  uint8_t id = 0;
  float xM = 0.0f;
  float yM = 0.0f;
  float vxMps = 0.0f;
  float vyMps = 0.0f;
  int16_t radialVelocityCms = 0;
  uint32_t lastSeenMs = 0;
  bool present = false;       // True only when detected in the current radar frame.
  bool velocityValid = false; // True only after a valid time-separated position match.
};

enum class CollisionRisk : uint8_t {
  NONE = 0,
  MODERATE,
  HIGH_RISK,
  CRITICAL
};

enum class ThreatDirection : uint8_t {
  UNKNOWN = 0,
  FRONT,
  RIGHT,
  REAR,
  LEFT
};

struct CollisionEstimate {
  bool valid = false;
  bool motionCompensated = false;
  uint8_t targetId = 0;
  CollisionRisk risk = CollisionRisk::NONE;
  ThreatDirection direction = ThreatDirection::UNKNOWN;
  float rangeM = 0.0f;
  float closingSpeedMps = 0.0f;
  float timeToClosestApproachS = 0.0f;
  float closestApproachM = 0.0f;
};

inline const char *collisionRiskName(CollisionRisk risk) {
  switch (risk) {
    case CollisionRisk::MODERATE: return "MODERATE";
    case CollisionRisk::HIGH_RISK: return "HIGH";
    case CollisionRisk::CRITICAL: return "CRITICAL";
    default: return "NONE";
  }
}

inline const char *threatDirectionName(ThreatDirection direction) {
  switch (direction) {
    case ThreatDirection::FRONT: return "FRONT";
    case ThreatDirection::RIGHT: return "RIGHT";
    case ThreatDirection::REAR: return "REAR";
    case ThreatDirection::LEFT: return "LEFT";
    default: return "UNKNOWN";
  }
}
