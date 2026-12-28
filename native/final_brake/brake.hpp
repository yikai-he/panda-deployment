#pragma once
#include <franky/motion/motion.hpp>
#include <ruckig/ruckig.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace panda {
using Pose = franka::CartesianPose;
using Point = std::array<double, 3>;
using Box = std::array<Point, 2>;

// Normal end of a Cartesian stream only. No Robot ownership or Python callbacks.
class FinalBrake : public franky::Motion<Pose> {
 public:
  FinalBrake(Point factors, Box ee, Box tcp, std::vector<Point> pads, double speed)
      : ee_(ee), tcp_(tcp), pads_(std::move(pads)), speed_(speed) {
    for (double f : factors)
      if (!(f > 0 && f <= 1)) throw std::invalid_argument("invalid brake dynamics");
    input_.control_interface = ruckig::ControlInterface::Velocity;
    input_.synchronization = ruckig::Synchronization::None;
    input_.current_position.fill(0);
    input_.target_velocity.fill(0);
    input_.target_acceleration.fill(0);
    // Franky 0.9.1 CartesianWaypointMotion::getAbsoluteInputLimits, Base axes.
    for (int i = 0; i < 6; ++i) {
      input_.max_velocity[i] = factors[0] * (i < 3 ? .68 : 2.5);
      input_.max_acceleration[i] = factors[1] * (i < 3 ? 1.6 : 4.);
      input_.max_jerk[i] = factors[2] * (i < 3 ? 416. : 2000.);
    }
  }

 protected:
  void initImpl(const franka::RobotState& state, const std::optional<Pose>& previous) override {
    // Stay on the same side of libfranka's low-pass filter as the last raw pose.
    // Use the robot's current command derivatives at handover, never a ROS snapshot.
    if (!previous || previous->hasElbow()) throw std::runtime_error("expected live Cartesian stream");
    origin_ = Eigen::Map<const Eigen::Matrix4d>(previous->O_T_EE.data());
    input_.current_velocity = state.O_dP_EE_c;
    input_.current_acceleration = state.O_ddP_EE_c;
    for (int i = 0; i < 6; ++i)
      if (!std::isfinite(input_.current_velocity[i]) || !std::isfinite(input_.current_acceleration[i]))
        throw std::runtime_error("invalid brake boundary");
    if (planner_.calculate(input_, trajectory_) < 0 ||
        !(trajectory_.get_duration() < 1.97))
      throw std::runtime_error("invalid final brake trajectory");
    elapsed_ = 0;
    held_ = 0;
  }

  Pose nextCommandImpl(const franka::RobotState&, franka::Duration dt, double, double,
                       const std::optional<Pose>&) override {
    elapsed_ += std::max(0.001, dt.toSec());
    std::array<double, 6> p, v, a;
    trajectory_.at_time(std::min(elapsed_, trajectory_.get_duration()), p, v, a);
    if (!(Eigen::Map<const Eigen::Vector3d>(v.data()).norm() <= speed_))
      throw std::runtime_error("final brake speed exceeded");
    std::array<double, 16> raw;
    Eigen::Map<Eigen::Matrix4d> pose(raw.data());
    pose = origin_;
    pose.topRightCorner<3,1>() += Eigen::Map<const Eigen::Vector3d>(p.data());
    Eigen::Map<const Eigen::Vector3d> rotation(p.data() + 3);
    if (rotation.norm() > 0)
      pose.topLeftCorner<3,3>() = Eigen::AngleAxisd(rotation.norm(), rotation.normalized())
                                  * origin_.topLeftCorner<3,3>();
    if (!pose.allFinite()) throw std::runtime_error("invalid final brake pose");
    check(ee_, pose.topRightCorner<3,1>());
    for (const auto& pad : pads_)
      check(tcp_, pose.topRightCorner<3,1>() +
            pose.topLeftCorner<3,3>() * Eigen::Map<const Eigen::Vector3d>(pad.data()));
    // Hold the endpoint for 20 additional callbacks to settle the 100 Hz filter.
    if (elapsed_ >= trajectory_.get_duration() && held_++ >= 20)
      return franka::MotionFinished(Pose(raw));
    return Pose(raw);
  }

 private:
  static void check(const Box& box, const Eigen::Vector3d& p) {
    for (int i = 0; i < 3; ++i)
      if (!(box[0][i] <= p[i] && p[i] <= box[1][i]))
        throw std::runtime_error("final brake outside workspace");
  }
  Box ee_, tcp_;
  std::vector<Point> pads_;
  double speed_, elapsed_{};
  int held_{};
  Eigen::Matrix4d origin_;
  ruckig::InputParameter<6> input_;
  ruckig::Trajectory<6> trajectory_;
  ruckig::Ruckig<6> planner_{.001};
};
}  // namespace panda
