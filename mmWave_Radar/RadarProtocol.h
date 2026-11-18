#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>
#include "RadarTypes.h"

struct RadarProtocolStats {
  uint32_t bytesReceived = 0;
  uint32_t validFrames = 0;
  uint32_t badFrames = 0;
  uint32_t lastFrameMs = 0;
  bool everReceivedFrame = false;
};

class RadarProtocol {
public:
  void begin(HardwareSerial &serial, int rxPin, int txPin,
             uint32_t baud = 256000);

  // Reads available UART bytes. Returns true when at least one valid frame
  // was decoded; detections then contains the newest decoded frame.
  bool poll(uint32_t nowMs, RadarDetection (&detections)[kMaxRadarTargets]);

  bool isStale(uint32_t nowMs) const;
  const RadarProtocolStats &stats() const { return stats_; }

private:
  static constexpr uint8_t kFrameLength = 30;
  static constexpr uint32_t kPartialFrameTimeoutMs = 150;
  static constexpr uint32_t kStaleTimeoutMs = 1200;
  static constexpr uint16_t kRxBufferSize = 2048;

  HardwareSerial *serial_ = nullptr;
  uint8_t frame_[kFrameLength] = {};
  uint8_t frameIndex_ = 0;
  uint32_t lastPartialByteMs_ = 0;
  RadarProtocolStats stats_;

  void requestMultiTargetMode();
  void resyncFrameBuffer();
  bool parseByte(uint8_t byte, uint32_t nowMs,
                 RadarDetection (&detections)[kMaxRadarTargets]);
  void decodeTargets(const uint8_t *bytes,
                     RadarDetection (&detections)[kMaxRadarTargets]);

  static int16_t decodeSignedRadar(uint8_t low, uint8_t high);
  static uint16_t decodeUnsignedRadar(uint8_t low, uint8_t high);
};
