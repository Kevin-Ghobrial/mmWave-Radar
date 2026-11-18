#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "CollisionPredictor.h"
#include "TargetTracker.h"

static TrackedTarget target(float x,float y,float vx,float vy) {
  TrackedTarget t; t.id=1; t.xM=x; t.yM=y; t.vxMps=vx; t.vyMps=vy;
  t.present=true; t.velocityValid=true; return t;
}
int main() {
  CollisionPredictor p;
  auto headOn=p.evaluate(target(0,2,0,-2));
  assert(headOn.valid && headOn.risk==CollisionRisk::HIGH_RISK);
  assert(fabsf(headOn.timeToClosestApproachS-1)<0.001f);
  assert(headOn.direction==ThreatDirection::FRONT);

  auto passing=p.evaluate(target(1,2,0,-1));
  assert(passing.valid && passing.risk==CollisionRisk::NONE);
  assert(fabsf(passing.closestApproachM-1)<0.001f);

  auto receding=p.evaluate(target(0,2,0,1));
  assert(receding.valid && receding.risk==CollisionRisk::NONE);
  assert(receding.timeToClosestApproachS<0);

  auto left=p.evaluate(target(-1,2,0.5f,-1));
  assert(left.valid && left.direction==ThreatDirection::LEFT);

  // For +X right/+Y forward and positive clockwise yaw, a stationary
  // target at (0,2) appears to move -1 m/s in X at 0.5 rad/s.
  auto yaw=p.evaluate(target(0,2,-1,0),0.5f,true);
  assert(!yaw.valid && yaw.motionCompensated);

  TargetTracker tracker;
  RadarDetection d1[kMaxRadarTargets] = {};
  TrackedTarget tracks[kMaxRadarTargets] = {};
  d1[0].present=true; d1[0].xMm=-500; d1[0].yMm=1500;
  d1[1].present=true; d1[1].xMm=500; d1[1].yMm=1500;
  tracker.update(d1,100,tracks);
  uint8_t leftId=0,rightId=0;
  for (uint8_t i=0;i<kMaxRadarTargets;i++) if(tracks[i].present) {
    if(tracks[i].xM<0) leftId=tracks[i].id; else rightId=tracks[i].id;
  }
  assert(leftId && rightId && leftId!=rightId);

  RadarDetection d2[kMaxRadarTargets] = {};
  d2[0].present=true; d2[0].xMm=500; d2[0].yMm=1500;
  d2[1].present=true; d2[1].xMm=-500; d2[1].yMm=1500;
  tracker.update(d2,200,tracks);
  bool leftFound=false,rightFound=false;
  for(uint8_t i=0;i<kMaxRadarTargets;i++) if(tracks[i].present) {
    if(tracks[i].xM<0 && tracks[i].id==leftId) leftFound=true;
    if(tracks[i].xM>0 && tracks[i].id==rightId) rightFound=true;
  }
  assert(leftFound && rightFound);
  puts("All host tests passed.");
}
