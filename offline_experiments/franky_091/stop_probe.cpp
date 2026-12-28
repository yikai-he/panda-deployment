// Planner-only replay. No Robot instance, FCI connection or device commands.
#include <franky/motion/stop_motion.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace franky;
using Input = ruckig::InputParameter<7>;

struct Probe : CartesianWaypointMotion {
  Probe() : CartesianWaypointMotion({}) {}

  void replay(const char* label, franka::RobotState state, double offset) {
    // Translation and orientation of the previous raw command were not logged.
    // Approximate Button's orientation by identity, offset x in the synthetic case.
    state.O_T_EE_c = {1,0,0,0, 0,1,0,0, 0,0,1,0, .6402769531163677,-.06808063102703266,.3143151495876285,1};
    auto pose = state.O_T_EE_c;
    pose[12] += offset;
    franka::CartesianPose previous(pose);
    Input in;
    initWaypointMotion(state, previous, in);
    Waypoint<CartesianState> stop{RobotPose(Affine::Identity()), ReferenceType::Relative,
                                  RelativeDynamicsFactor::MAX_DYNAMICS()};
    setNewWaypoint(state, previous, stop, in);
    auto [v,a,j] = getAbsoluteInputLimits();
    auto factor = stop.relative_dynamics_factor * RelativeDynamicsFactor(.05);
    if (!factor.max_dynamics() || in.enabled[6]) throw std::runtime_error("unexpected stop mode");
    in.max_velocity = toStd<7>(factor.velocity() * v);
    in.max_acceleration = toStd<7>(factor.acceleration() * a);
    in.max_jerk = toStd<7>(factor.jerk() * j);
    in.synchronization = ruckig::Synchronization::TimeIfNecessary;
    for (int i=0; i<6; ++i) {
      if (std::abs(in.current_velocity[i]-state.O_dP_EE_c[i]) > 1e-10 ||
          std::abs(in.current_acceleration[i]-state.O_ddP_EE_c[i]) > 1e-10 ||
          std::abs(in.target_position[i]) > 1e-10 ||
          std::abs(in.target_velocity[i]) > 1e-10 ||
          std::abs(in.target_acceleration[i]) > 1e-10)
        throw std::runtime_error("unexpected boundary state");
    }
    std::cout << label << " axis limits " << in.max_velocity[0] << " "
              << in.max_acceleration[0] << " " << in.max_jerk[0] << "\n";
    ruckig::Ruckig<7> planner(Robot::control_rate);
    ruckig::OutputParameter<7> out;
    double peak=0, peak_acc=0, min_vz=0;
    int peak_ms=0;
    for (int step=1; step<=1000; ++step) {
      const auto status = planner.update(in,out);
      if (status < 0) throw std::runtime_error("Ruckig error");
      out.pass_to_input(in);
      const auto x = getControlSignal(in).O_T_EE;
      if (step == 1)
        std::cout << "first dx from O_T_EE_c (um) " << 1e6*(x[12]-state.O_T_EE_c[12])
                  << " vz (mm/s) " << 1e3*in.current_velocity[2]
                  << " az (m/s^2) " << in.current_acceleration[2] << "\n";
      if (x[14]-pose[14] > peak) { peak=x[14]-pose[14]; peak_ms=step; }
      min_vz=std::min(min_vz,in.current_velocity[2]);
      peak_acc=std::max(peak_acc,std::abs(in.current_acceleration[2]));
      if (status == ruckig::Result::Finished) {
        std::cout << "finished_ms " << step << " peak_z_mm " << 1e3*peak
                  << " peak_ms " << peak_ms << " min_vz_mm_s " << 1e3*min_vz
                  << " peak_abs_az " << peak_acc << " end_z_mm " << 1e3*(x[14]-pose[14]) << "\n";
        return;
      }
    }
    throw std::runtime_error("not finished");
  }
};

int main() {
  std::cout << std::setprecision(9);
  // Session d13fc256, last Python snapshot before interrupt, not a 1 kHz trace.
  franka::RobotState state{};
  state.O_dP_EE_c={-.027402989310809645,-.014764465822811323,.033999956580432755,
                  -1.0781799277929771e-13,-4.7545586039036554e-12,-2.581268511966101e-11};
  state.O_ddP_EE_c={-1.1102230246251565e-10,0.,5.551115123125783e-11,
                    -1.7806166157342184e-10,1.4987289800068356e-11,-4.1633340187196794e-10};
  Probe().replay("snapshot",state,0);
  state.O_ddP_EE_c={.04,-.03,.08,0.,0.,0.};
  Probe().replay("synthetic",state,.00005);
}
