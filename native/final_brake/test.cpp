// Exercise the actual motion callbacks without a Robot or an FCI connection.
#include "brake.hpp"
#include <franka/lowpass_filter.h>
#include <franka/rate_limiting.h>
#include <franky/motion/motion_generator.hpp>
#include <cassert>
#include <iostream>

using namespace panda;
const Box box{{{.2,-.3,.1},{.8,.3,.5}}};
const Pose start(std::array<double,16>{1,0,0,0, 0,1,0,0, 0,0,1,0, .640277,-.068081,.314315,1});

void replay(Point velocity, Point acceleration, unsigned interval = 1) {
  franka::RobotState state{};
  for (int i=0; i<3; ++i) {
    state.O_dP_EE_c[i] = velocity[i];
    state.O_ddP_EE_c[i] = acceleration[i];
  }
  FinalBrake brake({.05,.05,.05},box,box,{{0,0,.01}},.08);
  brake.init(nullptr,state,start);
  auto last = start;
  int still = 0;
  for (int ms=interval; ms<2000; ms+=interval) {
    auto out = brake.nextCommand(state,franka::Duration(interval),0,0,last);
    for (int i=0; i<3; ++i) {
      double dx = out.O_T_EE[12+i]-last.O_T_EE[12+i];
      double dt = interval*.001;
      if (ms == interval)
        assert(std::abs(dx-velocity[i]*dt-.5*acceleration[i]*dt*dt) <= 20.8*dt*dt*dt/6+1e-14);
      assert(dx*velocity[i] >= -1e-15);
      assert(std::abs(dx) <= .034*dt+1e-12);
    }
    still = (out.O_T_EE == last.O_T_EE) ? still+1 : 0;
    if (out.motion_finished) {
      assert(still >= 5);
      std::cout << ms << " ms, delta mm:";
      for (int i=12; i<15; ++i) std::cout << " " << 1000*(out.O_T_EE[i]-start.O_T_EE[i]);
      std::cout << "\n";
      return;
    }
    last = out;
  }
  throw std::runtime_error("brake did not finish");
}

struct Stream : franky::Motion<Pose> {
  Pose nextCommandImpl(const franka::RobotState&, franka::Duration, double, double,
                       const std::optional<Pose>&) override { return start; }
};

// A synthetic steady-speed handover including libfranka 0.9.2's default filter and limiter.
void filtered() {
  using namespace franka;
  RobotState s{};
  s.O_T_EE_c = start.O_T_EE;
  s.O_dP_EE_c[2] = .034;
  s.O_T_EE_c[14] -= .034 / (2*M_PI*kDefaultCutoffFrequency);
  franky::MotionGenerator<Pose> generator(nullptr, std::make_shared<Stream>());
  generator(s,Duration(0));
  generator.updateMotion(std::make_shared<FinalBrake>(Point{.05,.05,.05},box,box,std::vector<Point>{},.08));
  for (int step=1; step<1000; ++step) {
    auto out = generator(s, Duration(1));
    auto filtered = cartesianLowpassFilter(kDeltaT,out.O_T_EE,s.O_T_EE_c,kDefaultCutoffFrequency);
    auto next = limitRate(kMaxTranslationalVelocity,kMaxTranslationalAcceleration,kMaxTranslationalJerk,
                          kMaxRotationalVelocity,kMaxRotationalAcceleration,kMaxRotationalJerk,
                          filtered,s.O_T_EE_c,s.O_dP_EE_c,s.O_ddP_EE_c);
    double v = (next[14]-s.O_T_EE_c[14])/kDeltaT;
    double a = (v-s.O_dP_EE_c[2])/kDeltaT;
    assert(v >= -1e-10 && v <= s.O_dP_EE_c[2]+1e-10);
    assert(std::abs(a) <= .080001 && std::abs(a-s.O_ddP_EE_c[2]) <= .020801);
    s.O_T_EE_c = next;
    s.O_dP_EE_c[2] = v;
    s.O_ddP_EE_c[2] = a;
    if (out.motion_finished) {
      std::cout << "filtered " << step << " ms, residual m/s " << v << ", m/s^2 " << a << "\n";
      assert(std::abs(v) < 1e-8 && std::abs(a) < 1e-5);
      return;
    }
  }
  assert(false);
}

void rotated() {
  Pose yaw90 = start;
  yaw90.O_T_EE[0] = yaw90.O_T_EE[5] = 0;
  yaw90.O_T_EE[1] = 1;
  yaw90.O_T_EE[4] = -1;
  franka::RobotState state{};
  state.O_dP_EE_c[0] = -.02;
  state.O_dP_EE_c[5] = .01;
  FinalBrake brake({.05,.05,.05},box,box,{{0,0,.01}},.08);
  brake.init(nullptr,state,yaw90);
  auto last = yaw90;
  for (int step=1; step<1000; ++step) {
    auto out = brake.nextCommand(state,franka::Duration(1),0,0,last);
    assert(out.O_T_EE[12] <= last.O_T_EE[12]+1e-14);
    assert(out.O_T_EE[13] == yaw90.O_T_EE[13]);
    assert(out.O_T_EE[0] <= last.O_T_EE[0]+1e-14);
    if (out.motion_finished) {
      assert(out.O_T_EE[12] < yaw90.O_T_EE[12] && out.O_T_EE[0] < 0);
      return;
    }
    last = out;
  }
  assert(false);
}

int main() {
  rotated();
  filtered();
  replay({-.027402989310809645,-.014764465822811323,.033999956580432755},
         {-1.1102230246251565e-10,0.,5.551115123125783e-11});
  replay({.02,-.01,-.025},{.04,-.03,.08});
  replay({-.034,.034,0},{0,0,0},3);
  replay({0,0,0},{0,0,0});
  franka::RobotState state{};
  state.O_dP_EE_c[0] = .034;
  for (int test=0; test<3; ++test) {
    FinalBrake brake({.05,.05,.05},box,box,{{.159722,0,0}},.08);
    if (test == 2) state.O_ddP_EE_c[0] = NAN;
    try {
      brake.init(nullptr,state,test == 1 ? std::nullopt : std::optional<Pose>(start));
      brake.nextCommand(state,franka::Duration(1),0,0,start);
      assert(false);
    } catch (const std::runtime_error&) {}
  }
}
