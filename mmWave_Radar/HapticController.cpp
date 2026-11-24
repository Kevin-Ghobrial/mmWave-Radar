#include "HapticController.h"

HapticCommand HapticController::makePreview(
    const CollisionEstimate &estimate, bool radarFresh) const {
  HapticCommand command;

  if (!radarFresh || !estimate.valid ||
      estimate.risk == CollisionRisk::NONE ||
      estimate.direction == ThreatDirection::UNKNOWN) {
    return command;
  }

  command.active = true;
  command.hardwareOutputEnabled = false;
  command.direction = estimate.direction;
  command.risk = estimate.risk;

  switch (estimate.risk) {
    case CollisionRisk::MODERATE:
      command.intensity = 90;
      command.pulseOnMs = 90;
      command.pulseOffMs = 350;
      break;
    case CollisionRisk::HIGH_RISK:
      command.intensity = 165;
      command.pulseOnMs = 160;
      command.pulseOffMs = 180;
      break;
    case CollisionRisk::CRITICAL:
      command.intensity = 235;
      command.pulseOnMs = 250;
      command.pulseOffMs = 70;
      break;
    default:
      command.active = false;
      break;
  }

  return command;
}
