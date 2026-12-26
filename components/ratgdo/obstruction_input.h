#pragma once

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "ratgdo_state.h"
#include "short_time.h"

#include <cinttypes>
#include <cstdint>

namespace esphome::ratgdo {

// The obstruction sensor's pin: an interrupt counts its low pulses, which loop() hands over for a check
// every OBSTRUCTION_CHECK_PERIOD. What a check shows is DoorControl's (obstruction_check()). Held by
// value in RATGDOComponent
//
// The sensor has 3 states: clear (high with a low pulse every 7 ms), obstructed (high) and asleep (low).
// The changes between awake and asleep are tricky: the voltage drops slowly when it falls asleep, and is
// high without pulses when it wakes up
class ObstructionInput {
 public:
  void set_pin(InternalGPIOPin *pin) { this->pin_ = pin; }
  InternalGPIOPin *pin() const { return this->pin_; }
  // Here, not in the .cpp: only the hub's setup() calls it, and a call costs flash
  void setup() {
    if (this->pin_ == nullptr) {
      return;
    }
    // Pull-up and inversion come from the pin config, so the interrupt edge follows it too
    this->pin_->setup();
    this->pin_->attach_interrupt(ObstructionInput::isr, this, gpio::INTERRUPT_FALLING_EDGE);
  }

  // Once more than OBSTRUCTION_CHECK_PERIOD has passed since the last check, calls
  // the door's obstruction_check() (door_control.h), which returns whether the sensor read asleep
  template<typename Door> void loop(uint32_t now, Door &door) {
    const uint16_t elapsed_ms = this->last_check_ms_.age(now);
    if (elapsed_ms <= OBSTRUCTION_CHECK_PERIOD) {
      return;
    }
    const uint32_t pulses = this->low_pulses_;  // read the ISR's count once
    this->log_gap_(pulses);
    const bool awake = now - this->last_asleep_ms_ > ASLEEP_SETTLE_MS;
    if (door.obstruction_check(pulses, elapsed_ms, awake, now, [this] { return this->line_high_(); })) {
      this->last_asleep_ms_ = now;
    }
    this->last_check_ms_.set(now);
    this->low_pulses_ = 0;
  }

 private:
  static void isr(ObstructionInput *arg);

  // Measurement only, nothing acts on it: logs each time the pulses stopped for longer than normal, timed from
  // pulse to pulse, and every 100 clear checks the normal gap
  void log_gap_(uint32_t pulses) {
    static const char *const GAP_TAG = "beam_gap";
    uint32_t gap;
    {
      InterruptLock lock;
      gap = this->longest_gap_us_;
      this->longest_gap_us_ = 0;
    }
    if (gap == 0 || gap > 2000000) {
      return;  // no pulse, or the first one after the sensor slept
    }
    if (this->normal_gap_us_ == 0 || gap < this->normal_gap_us_) {
      this->normal_gap_us_ = gap;
    }
    if (gap > this->normal_gap_us_ + this->normal_gap_us_ / 2) {
      ESP_LOGD(GAP_TAG, "Beam gap %" PRIu32 " us (normal %" PRIu32 " us, %" PRIu32 " pulses this check)", gap,
               this->normal_gap_us_, pulses);
      return;
    }
    if (gap > this->clear_gap_us_) {
      this->clear_gap_us_ = gap;
    }
    if (++this->clear_checks_ == 100) {
      ESP_LOGD(GAP_TAG, "Beam clear, longest gap %" PRIu32 " us (normal %" PRIu32 " us, %" PRIu32 " pulses this check)",
               this->clear_gap_us_, this->normal_gap_us_, pulses);
      this->clear_checks_ = 0;
      this->clear_gap_us_ = 0;
    }
  }

  // No pin reads low, as asleep
  bool line_high_() const { return this->pin_ != nullptr && this->pin_->digital_read(); }

  volatile uint16_t low_pulses_{0};  // since the last check
  volatile uint32_t last_pulse_us_{0};
  volatile uint32_t longest_gap_us_{0};  // between two pulses, since the last check
  uint32_t normal_gap_us_{0};            // the shortest a check has shown
  uint32_t clear_gap_us_{0};             // the longest in the clear checks counted
  uint8_t clear_checks_{0};
  ShortTime last_check_ms_;
  uint32_t last_asleep_ms_{0};
  InternalGPIOPin *pin_{nullptr};  // null with input_obst_pin: none
};

}  // namespace esphome::ratgdo
