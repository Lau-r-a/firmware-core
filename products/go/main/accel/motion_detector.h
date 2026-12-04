#pragma once

/**
 * Classifies "moving" vs "still" from sparse high-pass-filtered accelerometer
 * samples (fork). The worker polls one sample every few hundred milliseconds;
 * walking, cycling, or riding in a vehicle produce dynamic acceleration well
 * above the threshold on a large share of polls, while a device lying on a
 * desk stays below it.
 *
 * Moving: at least `moving_active_count` active samples within the last
 * `window_samples` polls.
 * Still: fewer than `still_active_count` active samples per window for
 * `still_after_ms`.
 */

#include "accel_sensor.h"

#include <cstdint>

#include "go_adaptive.h"

class MotionDetector {
public:
  struct Config {
    uint16_t active_threshold_mg = 60; ///< Dynamic acceleration counted as activity
    uint8_t window_samples = 25;       ///< Sliding window length (polls)
    uint8_t moving_active_count = 6;   ///< Active polls per window to declare Moving
    uint8_t still_active_count = 2;    ///< Fewer active polls than this count as quiet
    uint32_t still_after_ms = 60000;   ///< Quiet time before declaring Still
    uint32_t max_sample_gap_ms = 5000; ///< Longer gaps restart the window
  };

  explicit MotionDetector(const Config &config) : _config(config) {}

  void set_still_after_ms(uint32_t ms) { _config.still_after_ms = ms; }
  const Config &config() const { return _config; }

  /// Feed one sample. Returns true when the reported state changed.
  bool update(const AccelReading &sample, uint32_t now_ms);
  MotionState state() const { return _state; }
  uint8_t active_in_window() const { return _active_count; }
  void reset();

  /// Euclidean magnitude in mg, saturating at UINT16_MAX.
  static uint32_t magnitude_mg(const AccelReading &sample);

private:
  Config _config;
  MotionState _state = MotionState::Unknown;
  uint32_t _history = 0; ///< Bit i = poll i ago was active (window <= 32)
  uint8_t _filled = 0;
  uint8_t _active_count = 0;
  bool _has_sample = false;
  uint32_t _last_sample_ms = 0;
  bool _quiet = false;
  uint32_t _quiet_since_ms = 0;
};
