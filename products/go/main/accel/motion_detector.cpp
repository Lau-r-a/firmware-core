#include "motion_detector.h"

#include <algorithm>
#include <cmath>

void MotionDetector::reset() {
  const Config config = _config;
  *this = MotionDetector(config);
}

uint32_t MotionDetector::magnitude_mg(const AccelReading &sample) {
  const double x = sample.x_mg;
  const double y = sample.y_mg;
  const double z = sample.z_mg;
  const double m = std::sqrt(x * x + y * y + z * z);
  return static_cast<uint32_t>(std::min(m, 65535.0));
}

bool MotionDetector::update(const AccelReading &sample, uint32_t now_ms) {
  if (!sample.is_valid()) {
    return false;
  }
  const uint8_t window = std::clamp<uint8_t>(_config.window_samples, 1, 32);

  if (_has_sample && (now_ms - _last_sample_ms) > _config.max_sample_gap_ms) {
    // A long gap (worker paused for a test or burst) makes the window stale.
    _history = 0;
    _filled = 0;
    _active_count = 0;
  }
  _has_sample = true;
  _last_sample_ms = now_ms;

  // Clipped samples saturate the axis, which is itself strong motion.
  const bool active =
      sample.clipped || magnitude_mg(sample) >= static_cast<uint32_t>(_config.active_threshold_mg);

  const uint32_t mask = window >= 32 ? UINT32_MAX : ((1u << window) - 1u);
  if (_filled == window && (_history & (1u << (window - 1)))) {
    --_active_count; // Oldest sample leaves the window.
  }
  _history = ((_history << 1) | (active ? 1u : 0u)) & mask;
  if (active) {
    ++_active_count;
  }
  if (_filled < window) {
    ++_filled;
  }

  const MotionState before = _state;
  if (_active_count >= _config.moving_active_count) {
    _state = MotionState::Moving;
    _quiet = false;
  } else if (_active_count < _config.still_active_count) {
    if (!_quiet) {
      _quiet = true;
      _quiet_since_ms = now_ms;
    }
    if (now_ms - _quiet_since_ms >= _config.still_after_ms) {
      _state = MotionState::Still;
    }
  } else {
    // Some activity, not enough for Moving: keep the current state and
    // restart the quiet timer so fidgeting does not count as stillness.
    _quiet = false;
  }
  return _state != before;
}
