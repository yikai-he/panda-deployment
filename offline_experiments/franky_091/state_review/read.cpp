// Diagnostic only. No Franky constructor, control loop, recovery or configuration.
#include <franka/robot.h>
#include <iomanip>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  try {
    std::cout << std::setprecision(17);
    franka::Robot robot(argv[1]);
    unsigned count = 0;
    robot.read([&](const franka::RobotState& state) {
      std::cout << state << '\n';
      return std::cout.good() && ++count < 101;
    });
    std::cout.flush();
    return count == 101 && std::cout.good() ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
