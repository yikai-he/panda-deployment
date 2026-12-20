// Standalone Ruckig 0.6.5, translation only. SI units, no robot API.
// Input per episode: period count, initial position, then one absolute goal per tick.
// Flush twelve p/v/a samples before reading the next feedback-dependent goal.
#include <array>
#include <iomanip>
#include <iostream>
#include <ruckig/ruckig.hpp>

int main() {
    using Vec = std::array<double, 3>;
    std::cout << std::setprecision(17);
    int n;
    constexpr double v = .68, a = 1.6, j = 416;
    while (std::cin >> n) {
        if (n <= 0) return 1;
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
            for (int step = 1; step <= 12; ++step) {
                path.at_time(step / 96.0, pos, in.current_velocity, in.current_acceleration);
                for (int i = 0; i < 3; ++i) pos[i] += origin[i];
                std::cout << path.get_duration();
                for (auto& vec : {pos, in.current_velocity, in.current_acceleration})
                    for (double x : vec) std::cout << ' ' << x;
                std::cout << '\n';
                if (step == 12) std::cout.flush();
            }
        }
    }
    return std::cin.eof() ? 0 : 4;
}
