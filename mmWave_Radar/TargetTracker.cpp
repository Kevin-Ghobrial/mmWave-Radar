#include "TargetTracker.h"

#include <math.h>

void TargetTracker::reset() {
  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    tracks_[i] = TrackState();
  }
}

uint8_t TargetTracker::allocateTrackId() {
  uint8_t id = nextTrackId_++;
  if (nextTrackId_ == 0) nextTrackId_ = 1;
  if (id == 0) id = nextTrackId_++;
  return id;
}

int TargetTracker::findReusableTrack(uint32_t nowMs) const {
  int oldestIndex = -1;
  uint32_t oldestAge = 0;

  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    const TrackState &state = tracks_[i];
    if (!state.initialized) return i;
    if (state.matchedThisFrame) continue;

    const uint32_t age = nowMs - state.target.lastSeenMs;
    if (age > kMaxAssociationDtMs) return i;
    if (oldestIndex < 0 || age > oldestAge) {
      oldestIndex = i;
      oldestAge = age;
    }
  }

  // If all slots are occupied, replace the oldest track not matched this frame.
  return oldestIndex;
}

void TargetTracker::update(
    const RadarDetection (&detections)[kMaxRadarTargets],
    uint32_t nowMs,
    TrackedTarget (&tracked)[kMaxRadarTargets]) {
  bool detectionUsed[kMaxRadarTargets] = {false, false, false};

  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    tracks_[i].matchedThisFrame = false;
    tracks_[i].target.present = false;
  }

  // Greedy global nearest-neighbour matching. This preserves IDs through
  // simple radar-slot reordering, but is not a multi-object tracking guarantee.
  for (uint8_t assignment = 0; assignment < kMaxRadarTargets; ++assignment) {
    int bestDetection = -1;
    int bestTrack = -1;
    float bestDistanceSq = 1.0e9f;

    for (uint8_t d = 0; d < kMaxRadarTargets; ++d) {
      if (!detections[d].present || detectionUsed[d]) continue;

      const float xM = float(detections[d].xMm) / 1000.0f;
      const float yM = float(detections[d].yMm) / 1000.0f;

      for (uint8_t t = 0; t < kMaxRadarTargets; ++t) {
        const TrackState &state = tracks_[t];
        if (!state.initialized || state.matchedThisFrame) continue;

        const uint32_t dtMs = nowMs - state.target.lastSeenMs;
        if (dtMs == 0 || dtMs > kMaxAssociationDtMs) continue;

        const float dx = xM - state.target.xM;
        const float dy = yM - state.target.yM;
        const float distanceSq = dx * dx + dy * dy;
        const float dtS = float(dtMs) / 1000.0f;
        const float gateM = kMaxAssociationSpeedMps * dtS +
                            kPositionToleranceM;
        const float gateSq = gateM * gateM;

        if (distanceSq <= gateSq && distanceSq < bestDistanceSq) {
          bestDistanceSq = distanceSq;
          bestDetection = d;
          bestTrack = t;
        }
      }
    }

    if (bestDetection < 0) break;

    const uint8_t d = uint8_t(bestDetection);
    const uint8_t t = uint8_t(bestTrack);
    TrackState &state = tracks_[t];
    const uint32_t dtMs = nowMs - state.target.lastSeenMs;
    const float newX = float(detections[d].xMm) / 1000.0f;
    const float newY = float(detections[d].yMm) / 1000.0f;

    if (dtMs >= kMinVelocityDtMs && dtMs <= kMaxAssociationDtMs) {
      const float dtS = float(dtMs) / 1000.0f;
      const float rawVx = (newX - state.target.xM) / dtS;
      const float rawVy = (newY - state.target.yM) / dtS;

      if (state.target.velocityValid) {
        state.target.vxMps =
            kVelocitySmoothingAlpha * rawVx +
            (1.0f - kVelocitySmoothingAlpha) * state.target.vxMps;
        state.target.vyMps =
            kVelocitySmoothingAlpha * rawVy +
            (1.0f - kVelocitySmoothingAlpha) * state.target.vyMps;
      } else {
        state.target.vxMps = rawVx;
        state.target.vyMps = rawVy;
      }
      state.target.velocityValid = true;
    } else {
      state.target.velocityValid = false;
    }

    state.target.xM = newX;
    state.target.yM = newY;
    state.target.radialVelocityCms = detections[d].radialVelocityCms;
    state.target.lastSeenMs = nowMs;
    state.target.present = true;
    state.matchedThisFrame = true;
    detectionUsed[d] = true;
  }

  // Start tracks for detections that could not be associated.
  for (uint8_t d = 0; d < kMaxRadarTargets; ++d) {
    if (!detections[d].present || detectionUsed[d]) continue;

    const int slot = findReusableTrack(nowMs);
    if (slot < 0) continue;

    TrackState &state = tracks_[slot];
    state = TrackState();
    state.initialized = true;
    state.matchedThisFrame = true;
    state.target.id = allocateTrackId();
    state.target.xM = float(detections[d].xMm) / 1000.0f;
    state.target.yM = float(detections[d].yMm) / 1000.0f;
    state.target.radialVelocityCms = detections[d].radialVelocityCms;
    state.target.lastSeenMs = nowMs;
    state.target.present = true;
    state.target.velocityValid = false;
    detectionUsed[d] = true;
  }

  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    tracked[i] = tracks_[i].target;
    tracked[i].present = tracks_[i].initialized &&
                         tracks_[i].matchedThisFrame;
  }
}
