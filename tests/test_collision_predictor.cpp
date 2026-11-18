#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "CollisionPredictor.h"
#include "TargetTracker.h"

static TrackedTarget makeTarget(float x, float y, float vx, float vy) {
  TrackedTarget target;
  target.id = 1;
  target.xM = x;
  target.yM = y;
  target.vxMps = vx;
  target.vyMps = vy;
  target.present = true;
  target.velocityValid = true;
  return target;
}

static void testHeadOnApproach() {
  CollisionPredictor predictor;
  const CollisionEstimate e =
      predictor.evaluate(makeTarget(0.0f, 2.0f, 0.0f, -2.0f));
  assert(e.valid);
  assert(e.risk == CollisionRisk::HIGH);
  assert(fabsf(e.timeToClosestApproachS - 1.0f) < 0.001f);
  assert(e.closestApproachM < 0.001f);
  assert(e.direction == ThreatDirection::FRONT);
}

static void testPassingBesideWearer() {
  CollisionPredictor predictor;
  const CollisionEstimate e =
      predictor.evaluate(makeTarget(1.0f, 2.0f, 0.0f, -1.0f));
  assert(e.valid);
  assert(e.risk == CollisionRisk::NONE);
  assert(fabsf(e.closestApproachM - 1.0f) < 0.001f);
}

static void testRecedingTarget() {
  CollisionPredictor predictor;
  const CollisionEstimate e =
      predictor.evaluate(makeTarget(0.0f, 2.0f, 0.0f, 1.0f));
  assert(e.valid);
  assert(e.risk == CollisionRisk::NONE);
  assert(e.timeToClosestApproachS < 0.0f);
}

static void testLeftApproach() {
  CollisionPredictor predictor;
  const CollisionEstimate e =
      predictor.evaluate(makeTarget(-1.0f, 2.0f, 0.5f, -1.0f));
  assert(e.valid);
  assert(e.risk == CollisionRisk::MODERATE);
  assert(e.direction == ThreatDirection::LEFT);
}

static void testYawRateCorrection() {
  CollisionPredictor predictor;
  // A stationary world target at (0, 2 m) appears to move at +1 m/s in X
  // when the sensor rotates at +0.5 rad/s. Correcting yaw should remove it.
  const CollisionEstimate e =
      predictor.evaluate(makeTarget(0.0f, 2.0f, 1.0f, 0.0f), 0.5f, true);
  assert(!e.valid);
  assert(e.motionCompensated);
}

static void testTrackerKeepsIdsWhenSlotsReorder() {
  TargetTracker tracker;
  RadarDetection first[kMaxRadarTargets] = {};
  TrackedTarget tracked[kMaxRadarTargets] = {};

  first[0].present = true;
  first[0].xMm = -500;
  first[0].yMm = 1500;
  first[1].present = true;
  first[1].xMm = 500;
  first[1].yMm = 1500;
  tracker.update(first, 100, tracked);

  uint8_t leftId = 0;
  uint8_t rightId = 0;
  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    if (!tracked[i].present) continue;
    if (tracked[i].xM < 0) leftId = tracked[i].id;
    else rightId = tracked[i].id;
  }
  assert(leftId != 0 && rightId != 0 && leftId != rightId);

  RadarDetection reordered[kMaxRadarTargets] = {};
  reordered[0].present = true;
  reordered[0].xMm = 500;
  reordered[0].yMm = 1500;
  reordered[1].present = true;
  reordered[1].xMm = -500;
  reordered[1].yMm = 1500;
  tracker.update(reordered, 200, tracked);

  bool foundLeft = false;
  bool foundRight = false;
  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    if (!tracked[i].present) continue;
    if (tracked[i].xM < 0 && tracked[i].id == leftId) foundLeft = true;
    if (tracked[i].xM > 0 && tracked[i].id == rightId) foundRight = true;
  }
  assert(foundLeft && foundRight);
}

int main() {
  testHeadOnApproach();
  testPassingBesideWearer();
  testRecedingTarget();
  testLeftApproach();
  testYawRateCorrection();
  testTrackerKeepsIdsWhenSlotsReorder();
  puts("All collision predictor and target tracker tests passed.");
  return 0;
}
