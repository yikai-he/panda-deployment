"""Compile only Franky v0.9.1 waypoint arithmetic in a temporary directory."""
from pathlib import Path
import argparse
import subprocess
import tempfile

PATCH = Path(__file__).with_name("relative-position.patch").resolve()
REVISION = "5333929ee51cf27d54803399166aaa0ddbc75fd3"
FILE = Path("src/motion/joint_waypoint_motion.cpp")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    args = parser.parse_args()

    def source(path):
        return subprocess.check_output(
            ["git", "-C", str(args.checkout), "show", f"{REVISION}:{path}"], text=True)

    header = source("include/franky/joint_state.hpp")
    state = header[header.index("class JointState {"):].split("};", 1)[0] + "};"
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        (root / FILE).parent.mkdir(parents=True)
        (root / FILE).write_text(source(FILE))
        for patched in (False, True):
            if patched:
                subprocess.run(["git", "apply", str(PATCH)], cwd=root, check=True)
            text = (root / FILE).read_text().split("void JointWaypointMotion::setNewWaypoint(", 1)[1]
            body = text.split("{", 1)[1].split("}", 1)[0]
            code = """
#include <Eigen/Core>
#include <utility>
#include <iostream>
using Vector7d = Eigen::Matrix<double,7,1>;
""" + state + """
enum class ReferenceType { Relative, Absolute };
struct Waypoint { JointState target; ReferenceType reference_type; };
struct Input { Vector7d current_position, target_position, target_velocity, target_acceleration; };
Vector7d toEigen(Vector7d x) { return x; }
template<int N> Vector7d toStd(Vector7d x) { return x; }
void evaluate(const Waypoint &new_waypoint, Input &input_parameter) {
""" + body + """
}
int main() {
  Input p;
  p.current_position << -.0698167, .00206158, -.0173088, -2.60884, .00007065, 2.61091, .698212;
  Vector7d velocity = Vector7d::Constant(.001);
  for (int i = 0; i < 3; ++i) {
    Vector7d x = Vector7d::Zero();
    if (i) x[6] = -.02;
    evaluate({JointState(x,velocity), i==2 ? ReferenceType::Absolute : ReferenceType::Relative}, p);
    Vector7d expected = x;
    if (i!=2 && PATCHED) expected += p.current_position;
    if (!p.target_position.isApprox(expected) || !p.target_velocity.isApprox(velocity)
        || !p.target_acceleration.isZero()) return 1;
    std::cout << i << "  " << p.target_position.transpose() << std::endl;
  }
}
"""
            (root / "test.cpp").write_text(code)
            subprocess.run(["c++", "-std=c++17", "-O2", "-I/usr/include/eigen3",
                            f"-DPATCHED={int(patched)}", "test.cpp", "-o", "test"], cwd=root, check=True)
            print("Patched" if patched else "Original", flush=True)
            subprocess.run([str(root / "test")], check=True)


if __name__ == "__main__":
    main()
