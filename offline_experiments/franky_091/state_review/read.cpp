// Diagnostic only. No Franky constructor, control loop, recovery or configuration.
#include "buffer.hpp"
#include <franka/robot.h>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  try {
    StateBuffer buffer;
    {
      franka::Robot robot(argv[1]);
      robot.read([&buffer](const franka::RobotState& state) {
        return buffer.append(state);
      });
    }
    return buffer.write(std::cout) ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
