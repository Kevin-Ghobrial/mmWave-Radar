#pragma once

#include "RadarTypes.h"

class TargetTracker {
public:
  void update(const RadarDetection (&detections)[kMaxRadarTargets],
              uint32_t nowMs,
              TrackedTarget (&tracked)[kMaxRadarTargets]);
  void reset();

private:
  struct TrackState {
    TrackedTarget target;
    bool initialized = false;
    bool matchedThisFrame = false;
  };

  static constexpr uint32_t kMinVelocityDtMs = 30;
  static constexpr uint32_t kMaxAssociationDtMs = 500;
  static constexpr float kMaxAssociationSpeedMps = 6.0f;
  static constexpr float kPositionToleranceM = 0.20f;
  static constexpr float kVelocitySmoothingAlpha = 0.45f;

  TrackState tracks_[kMaxRadarTargets];
  uint8_t nextTrackId_ = 1;

  int findReusableTrack(uint32_t nowMs) const;
  uint8_t allocateTrackId();
};
