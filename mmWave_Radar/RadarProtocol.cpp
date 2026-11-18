#include "RadarProtocol.h"

namespace {
const uint8_t kFrameHeader[] = {0xAA, 0xFF, 0x03, 0x00};
const uint8_t kFrameFooter[] = {0x55, 0xCC};

// RD-03D V2 direct mode-selection command from the vendor quickstart.
// The RD-03 (without "D") uses a different configuration protocol.
const uint8_t kMultiTargetCommand[] = {
  0xFD, 0xFC, 0xFB, 0xFA,
  0x02, 0x00, 0x90, 0x00,
  0x04, 0x03, 0x02, 0x01
};
}

void RadarProtocol::begin(HardwareSerial &serial, int rxPin, int txPin,
                          uint32_t baud) {
  serial_ = &serial;
  serial_->setRxBufferSize(kRxBufferSize);
  serial_->begin(baud, SERIAL_8N1, rxPin, txPin);

  // Preserve the startup sequence used by the existing working prototype.
  delay(400);
  requestMultiTargetMode();
  delay(100);
  while (serial_->available() > 0) {
    serial_->read();
  }

  frameIndex_ = 0;
  stats_ = RadarProtocolStats();
}

void RadarProtocol::requestMultiTargetMode() {
  if (serial_ == nullptr) return;
  serial_->write(kMultiTargetCommand, sizeof(kMultiTargetCommand));
  serial_->flush();
}

bool RadarProtocol::isStale(uint32_t nowMs) const {
  if (!stats_.everReceivedFrame) return true;
  return (uint32_t)(nowMs - stats_.lastFrameMs) > kStaleTimeoutMs;
}

bool RadarProtocol::poll(
    uint32_t nowMs,
    RadarDetection (&detections)[kMaxRadarTargets]) {
  if (serial_ == nullptr) return false;

  bool receivedFrame = false;
  uint16_t processed = 0;

  // Bound work per loop so serial parsing cannot monopolize the ESP32 loop.
  while (serial_->available() > 0 && processed < 512) {
    const uint8_t byte = (uint8_t)serial_->read();
    ++processed;
    ++stats_.bytesReceived;
    if (parseByte(byte, nowMs, detections)) receivedFrame = true;
  }

  return receivedFrame;
}

int16_t RadarProtocol::decodeSignedRadar(uint8_t low, uint8_t high) {
  // Preserve the sign-magnitude decoding convention from the original sketch.
  // Validate this against known left/right and approach/recede test cases.
  const uint16_t raw = uint16_t(low) | (uint16_t(high) << 8);
  const int16_t magnitude = int16_t(raw & 0x7FFF);
  return (raw & 0x8000) ? magnitude : -magnitude;
}

uint16_t RadarProtocol::decodeUnsignedRadar(uint8_t low, uint8_t high) {
  return uint16_t(low) | (uint16_t(high) << 8);
}

void RadarProtocol::decodeTargets(
    const uint8_t *bytes,
    RadarDetection (&detections)[kMaxRadarTargets]) {
  for (uint8_t i = 0; i < kMaxRadarTargets; ++i) {
    const uint8_t offset = 4 + 8 * i;
    RadarDetection &detection = detections[i];

    bool hasData = false;
    for (uint8_t j = 0; j < 8; ++j) {
      if (bytes[offset + j] != 0) {
        hasData = true;
        break;
      }
    }

    detection.present = hasData;
    detection.xMm = decodeSignedRadar(bytes[offset], bytes[offset + 1]);
    detection.yMm = decodeSignedRadar(bytes[offset + 2], bytes[offset + 3]);
    detection.radialVelocityCms =
        decodeSignedRadar(bytes[offset + 4], bytes[offset + 5]);
    detection.resolutionMm =
        decodeUnsignedRadar(bytes[offset + 6], bytes[offset + 7]);
  }
}

void RadarProtocol::resyncFrameBuffer() {
  while (frameIndex_ >= sizeof(kFrameHeader)) {
    bool headerMatches = true;
    for (uint8_t i = 0; i < sizeof(kFrameHeader); ++i) {
      if (frame_[i] != kFrameHeader[i]) {
        headerMatches = false;
        break;
      }
    }
    if (headerMatches) break;

    for (uint8_t i = 1; i < frameIndex_; ++i) {
      frame_[i - 1] = frame_[i];
    }
    --frameIndex_;
  }
}

bool RadarProtocol::parseByte(
    uint8_t byte, uint32_t nowMs,
    RadarDetection (&detections)[kMaxRadarTargets]) {
  if (frameIndex_ != 0 &&
      (uint32_t)(nowMs - lastPartialByteMs_) > kPartialFrameTimeoutMs) {
    ++stats_.badFrames;
    frameIndex_ = 0;
  }
  lastPartialByteMs_ = nowMs;

  if (frameIndex_ >= kFrameLength) frameIndex_ = 0;
  frame_[frameIndex_++] = byte;
  resyncFrameBuffer();

  if (frameIndex_ != kFrameLength) return false;

  const bool footerMatches =
      frame_[28] == kFrameFooter[0] && frame_[29] == kFrameFooter[1];

  if (footerMatches) {
    decodeTargets(frame_, detections);
    ++stats_.validFrames;
    stats_.everReceivedFrame = true;
    stats_.lastFrameMs = nowMs;
    frameIndex_ = 0;
    return true;
  }

  ++stats_.badFrames;
  // Search the damaged frame for a possible new header.
  for (uint8_t i = 1; i < kFrameLength; ++i) {
    frame_[i - 1] = frame_[i];
  }
  frameIndex_ = kFrameLength - 1;
  resyncFrameBuffer();
  return false;
}
