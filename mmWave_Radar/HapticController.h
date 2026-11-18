#pragma once

#include "RadarTypes.h"

struct HapticCommand {
  bool active = false;
  bool hardwareOutputEnabled = false; // Deliberately false until driver/pins are selected.
  ThreatDirection direction = ThreatDirection::UNKNOWN;
  CollisionRisk risk = CollisionRisk::NONE;
  uint8_t intensity = 0; // Suggested PWM value, 0-255; preview only.
  uint16_t pulseOnMs = 0;
  uint16_t pulseOffMs = 0;
};

class HapticController {
public:
  // Produces a directional feedback proposal. It does not drive GPIO pins.
  HapticCommand makePreview(const CollisionEstimate &estimate,
                            bool radarFresh) const;
};
