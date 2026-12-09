#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include <stdint.h>

// This header is shared by the Nano sketch and the host behavior tests.
namespace robot {

// CONFIGURATION: verify ESC neutral/endpoints and arm travel before enabling.
static const int RC_CENTER_US = 1500;
static const int RC_DEADBAND_US = 40;
static const uint32_t SIGNAL_TIMEOUT_MS = 250;
static const int ESC_NEUTRAL_US = 1500;
// Elevon-style tank mix: CH1 steering, CH2 forward/reverse throttle.
// Use +1 or -1 to reverse an input or an individual motor side.
static const uint8_t STEERING_CHANNEL = 0;
static const uint8_t THROTTLE_CHANNEL = 1;
static const int8_t STEERING_DIRECTION = 1;
static const int8_t THROTTLE_DIRECTION = 1;
static const int8_t LEFT_ESC_DIRECTION = 1;
static const int8_t RIGHT_ESC_DIRECTION = 1;
static const int ARM_MIN_US[4] = {1100, 1100, 1100, 1100};
static const int ARM_MAX_US[4] = {1900, 1900, 1900, 1900};
static const int ARM_START_US[4] = {1500, 1500, 1500, 1500};
static const int8_t ARM_DIRECTION[4] = {1, 1, 1, 1};
static const int ARM_SPEED_US_PER_SECOND[4] = {300, 250, 250, 300};
// CH1/CH2: velocity with center-to-hold. CH3/CH4: stick position selects
// joint position, suitable for controls that do not return to center.
static const bool ARM_POSITION_CONTROL[4] = {false, false, true, true};

struct Input { uint16_t channel[6]; };
enum class Mode : uint8_t { Unknown, Arm, Vehicle };

inline int magnitude(int v) { return v < 0 ? -v : v; }
inline int clamp(int v, int low, int high) {
  return v < low ? low : (v > high ? high : v);
}
inline bool validInput(const Input &f) {
  for (uint8_t i = 0; i < 5; ++i)
    if (f.channel[i] < 900 || f.channel[i] > 2100) return false;
  return true;
}
// Stick values become -1000..1000 with a rescaled neutral deadband.
inline int axis(uint16_t us) {
  int delta = clamp(us, 1000, 2000) - RC_CENTER_US;
  int distance = magnitude(delta);
  if (distance <= RC_DEADBAND_US) return 0;
  int scaled = (distance - RC_DEADBAND_US) * 1000L /
               (500 - RC_DEADBAND_US);
  return delta < 0 ? -scaled : scaled;
}

class Controller {
public:
  Controller() {
    for (uint8_t i = 0; i < 4; ++i) armMilliUs_[i] = ARM_START_US[i] * 1000L;
  }

  // Call for each valid frame and at least every 20 ms when data stops.
  // A null frame means no new valid i-BUS frame.
  void update(uint32_t now, const Input *frame) {
    uint32_t dt = haveTick_ ? now - lastTick_ : 0;
    lastTick_ = now;
    haveTick_ = true;
    if (dt > 50) dt = 50;  // A delayed loop never causes a large arm jump.
    left_ = right_ = ESC_NEUTRAL_US;

    // Detect a gap even if the first returning frame arrives on this update.
    if (haveInput_ && now - lastFrame_ >= SIGNAL_TIMEOUT_MS) trip();
    if (frame) {
      if (!validInput(*frame)) { trip(); return; }
      input_ = *frame;
      lastFrame_ = now;
      haveInput_ = true;
    }
    if (!haveInput_) return;

    // CH5 is the only switch: low/default = vehicle, high = arm.
    // No CH6 interlock, stick centering or enabling delay.
    mode_ = input_.channel[4] < 1300 ? Mode::Vehicle :
            input_.channel[4] > 1700 ? Mode::Arm : Mode::Unknown;
    armed_ = mode_ != Mode::Unknown;
    if (!armed_) return;

    if (mode_ == Mode::Vehicle) {
      const int throttle = axis(input_.channel[THROTTLE_CHANNEL]) * THROTTLE_DIRECTION;
      const int steering = axis(input_.channel[STEERING_CHANNEL]) * STEERING_DIRECTION;
      int left = throttle + steering;
      int right = throttle - steering;
      int peak = magnitude(left);
      if (magnitude(right) > peak) peak = magnitude(right);
      // Preserve the left/right ratio when both inputs are large. Explicit
      // 32-bit multiplication avoids overflow on the 16-bit AVR int type.
      if (peak > 1000) {
        left = left * 1000L / peak;
        right = right * 1000L / peak;
      }
      left_ = ESC_NEUTRAL_US + LEFT_ESC_DIRECTION * (left * 500L / 1000);
      right_ = ESC_NEUTRAL_US + RIGHT_ESC_DIRECTION * (right * 500L / 1000);
    } else {
      for (uint8_t i = 0; i < 4; ++i) {
        if (ARM_POSITION_CONTROL[i]) {
          int stick = clamp(input_.channel[i], 1000, 2000);
          if (ARM_DIRECTION[i] < 0) stick = 3000 - stick;
          const int32_t target = (ARM_MIN_US[i] +
            (stick - 1000) * (int32_t)(ARM_MAX_US[i] - ARM_MIN_US[i]) / 1000) * 1000L;
          const int32_t step = ARM_SPEED_US_PER_SECOND[i] * (int32_t)dt;
          int32_t delta = target - armMilliUs_[i];
          if (delta > step) delta = step;
          if (delta < -step) delta = -step;
          armMilliUs_[i] += delta;
        } else {
          // milli-microseconds retain slow stick motion without float arithmetic.
          armMilliUs_[i] += axis(input_.channel[i]) *
            (int32_t)ARM_SPEED_US_PER_SECOND[i] * (int32_t)dt / 1000 * ARM_DIRECTION[i];
        }
        const int32_t low = ARM_MIN_US[i] * 1000L;
        const int32_t high = ARM_MAX_US[i] * 1000L;
        if (armMilliUs_[i] < low) armMilliUs_[i] = low;
        if (armMilliUs_[i] > high) armMilliUs_[i] = high;
      }
    }
  }

  bool armed() const { return armed_; }
  const char *enableReason() const {
    if (!haveInput_) return "NO_IBUS";
    return mode_ == Mode::Unknown ? "CHECK_CH5" : "READY";
  }
  Mode mode() const { return mode_; }
  int leftUs() const { return left_; }
  int rightUs() const { return right_; }
  int armUs(uint8_t joint) const { return armMilliUs_[joint] / 1000; }

private:
  void trip() {
    haveInput_ = false;
    armed_ = false;
  }
  Input input_ = {{1500, 1500, 1500, 1500, 1000, 1000}};
  Mode mode_ = Mode::Unknown;
  bool armed_ = false, haveInput_ = false, haveTick_ = false;
  uint32_t lastFrame_ = 0, lastTick_ = 0;
  int left_ = ESC_NEUTRAL_US, right_ = ESC_NEUTRAL_US;
  int32_t armMilliUs_[4];
};

// Native FlySky servo i-BUS: 115200 baud, 8N1, 32-byte 0x20/0x40 packets.
// Checks both checksum and the first five channel ranges (CH6 is ignored). No dynamic allocation,
// SoftwareSerial or extra timer library; Servo owns Timer1 on the ATmega328P.
class IbusDecoder {
public:
  bool feed(uint8_t byte, uint32_t now, Input &out) {
    if (count_ && now - lastByte_ > 3) count_ = 0;
    lastByte_ = now;
    bytes_[count_++] = byte;
    if (count_ < 32) return false;
    bool valid = bytes_[0] == 0x20 && bytes_[1] == 0x40;
    uint16_t checksum = 0xffff;
    for (uint8_t i = 0; i < 30; ++i) checksum -= bytes_[i];
    if (checksum != (uint16_t)(bytes_[30] | ((uint16_t)bytes_[31] << 8)))
      valid = false;
    Input candidate;
    if (valid) {
      for (uint8_t i = 0; i < 6; ++i)
        candidate.channel[i] = bytes_[2+2*i] | ((uint16_t)bytes_[3+2*i] << 8);
      valid = validInput(candidate);
    }
    if (valid) { out = candidate; count_ = 0; return true; }
    // Sliding window recovers from noise or a dropped byte without a gap.
    for (uint8_t i = 1; i < 32; ++i) bytes_[i-1] = bytes_[i];
    count_ = 31;
    return false;
  }
private:
  uint8_t bytes_[32] = {};
  uint8_t count_ = 0;
  uint32_t lastByte_ = 0;
};

}  // namespace robot
#endif
