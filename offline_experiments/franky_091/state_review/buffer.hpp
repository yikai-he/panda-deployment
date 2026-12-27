#pragma once

#include <franka/robot_state.h>
#include <array>
#include <cstddef>
#include <iomanip>
#include <ostream>

// Allocate and initialize all slots before entering Robot::read. Copy the
// complete state (including device time and error flags) before it is reused.
class StateBuffer {
 public:
  bool append(const franka::RobotState& state) {
    if (count_ == states_.size()) return false;
    states_[count_++] = state;
    return count_ < states_.size();
  }

  bool write(std::ostream& out) const {
    if (count_ != states_.size()) return false;
    out << std::setprecision(17);
    for (const auto& state : states_) out << state << '\n';
    return out.flush().good();
  }

 private:
  std::array<franka::RobotState, 101> states_{};
  std::size_t count_ = 0;
};
