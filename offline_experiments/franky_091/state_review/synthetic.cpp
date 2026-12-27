#include <franka/robot.h>
#include <iostream>
int main() {
  franka::RobotState s{};
  s.O_T_EE = s.O_T_EE_d = s.O_T_EE_c = {1,0,0,0,0,1,0,0,0,0,1,0,.435,-.038,.149,1};
  s.robot_mode=franka::RobotMode::kIdle;
  for(unsigned i=0;i<101;++i){
    s.time=franka::Duration(i);
    if(i==100){ s.robot_mode=franka::RobotMode::kReflex; s.cartesian_collision[2]=2; s.O_T_EE_c[15]=0; }
    std::cout << s << std::endl;
  }
}
