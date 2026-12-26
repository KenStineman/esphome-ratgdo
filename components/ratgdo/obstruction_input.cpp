#include "obstruction_input.h"

namespace esphome::ratgdo {

void IRAM_ATTR HOT ObstructionInput::isr(ObstructionInput *arg) {
  const uint32_t now = micros();
  const uint32_t gap = now - arg->last_pulse_us_;
  if (gap > arg->longest_gap_us_) {
    arg->longest_gap_us_ = gap;
  }
  arg->last_pulse_us_ = now;
  arg->low_pulses_ = arg->low_pulses_ + 1;
}

}  // namespace esphome::ratgdo
