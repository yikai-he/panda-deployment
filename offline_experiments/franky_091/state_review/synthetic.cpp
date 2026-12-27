// Offline only. Exercise the same copy, stop condition and serializer as read.cpp.
#include "buffer.hpp"
#include <iostream>
#include <sstream>

int main() {
  StateBuffer buffer;
  franka::RobotState s{};
  s.O_T_EE = s.O_T_EE_d = s.O_T_EE_c = {1,0,0,0,0,1,0,0,0,0,1,0,.435,-.038,.149,1};
  s.robot_mode = franka::RobotMode::kIdle;
  for (unsigned i = 0; i < 101; ++i) {
    s.time = franka::Duration(i);
    s.q[6] = .7 - i * .00001;
    if (i == 100) {
      std::ostringstream incomplete;
      if (buffer.write(incomplete) || !incomplete.str().empty()) return 2;
      s.robot_mode = franka::RobotMode::kReflex;
      s.cartesian_collision[2] = 2;
      s.O_T_EE_c[15] = 0;
    }
    if (buffer.append(s) != (i < 100)) return 3;
  }
  s.time = franka::Duration(999);
  if (buffer.append(s)) return 4;
  return buffer.write(std::cout) ? 0 : 1;
}
