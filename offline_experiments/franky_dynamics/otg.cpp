// Standalone Ruckig 0.6.5, translation only. SI units, no robot API.
// Each record contains N, period in ms, sample stride, three axis bounds,
// initial XYZ and N absolute XYZ targets. Output rows are t_plan, p,v,a.
#include <array>
#include <iomanip>
#include <iostream>
#include <ruckig/ruckig.hpp>

int main() {
    using Vec = std::array<double, 3>;
    std::cout << std::setprecision(17);
    int n, period, stride;
    double v, a, j;
    while (std::cin >> n >> period >> stride >> v >> a >> j) {
        if (n <= 0 || stride <= 0 || period <= 0 || period % stride) return 1;
        ruckig::Ruckig<3> otg(0.001);
        ruckig::InputParameter<3> in;
        in.synchronization = ruckig::Synchronization::Time;
        in.max_velocity.fill(v);
        in.max_acceleration.fill(a);
        in.max_jerk.fill(j);
        in.target_velocity.fill(0);
        in.target_acceleration.fill(0);
        in.current_velocity.fill(0);
        in.current_acceleration.fill(0);
        Vec pos;
        for (auto& x : pos) if (!(std::cin >> x)) return 2;
        for (int k = 0; k < n; ++k) {
            // Fixed orientation, reset the translation origin, carry derivatives.
            Vec origin = pos;
            in.current_position.fill(0);
            for (int axis = 0; axis < 3; ++axis) {
                double target;
                if (!(std::cin >> target)) return 2;
                in.target_position[axis] = target - origin[axis];
            }
            ruckig::Trajectory<3> path;
            auto status = otg.calculate(in, path);
            if (status < 0) {
                std::cerr << "Ruckig error " << status << " at step " << k+1 << '\n';
                return 3;
            }
            for (int ms = stride; ms <= period; ms += stride) {
                path.at_time(ms * 0.001, pos, in.current_velocity, in.current_acceleration);
                for (int i = 0; i < 3; ++i) pos[i] += origin[i];
                std::cout << path.get_duration();
                for (auto& vec : {pos, in.current_velocity, in.current_acceleration})
                    for (double x : vec) std::cout << ' ' << x;
                std::cout << '\n';
            }
        }
    }
    return std::cin.eof() ? 0 : 4;
}
