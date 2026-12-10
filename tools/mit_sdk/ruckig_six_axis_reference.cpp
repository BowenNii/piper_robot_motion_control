#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include <ruckig/ruckig.hpp>

int main(int argc, char** argv) {
    // Expects: 6 start + 6 goal + 6 max_vel + 6 max_acc + 6 max_jerk = 30 args
    if (argc != 31) {
        std::cerr << "Expected 6 start, 6 goal, 6 max_vel, 6 max_acc, 6 max_jerk\n";
        return 2;
    }

    constexpr double period = 0.005;
    ruckig::Ruckig<6> generator(period);
    ruckig::InputParameter<6> input;
    for (int i = 0; i < 6; ++i) {
        input.current_position[i] = std::stod(argv[1 + i]);
        input.target_position[i] = std::stod(argv[7 + i]);
        input.max_velocity[i] = std::stod(argv[13 + i]);
        input.max_acceleration[i] = std::stod(argv[19 + i]);
        input.max_jerk[i] = std::stod(argv[25 + i]);
    }
    input.synchronization = ruckig::Synchronization::Time;
    input.duration_discretization = ruckig::DurationDiscretization::Discrete;

    ruckig::Trajectory<6> reference;
    if (generator.calculate(input, reference) < 0) {
        std::cerr << "Ruckig could not calculate the 6-DOF reference\n";
        return 1;
    }

    const double duration = reference.get_duration();
    const long steps = std::lround(duration / period);
    if (!std::isfinite(duration) || steps <= 0 || std::abs(steps * period - duration) > 1e-9) {
        std::cerr << "Ruckig duration is not aligned to the 5 ms control period\n";
        return 1;
    }

    std::cout << std::setprecision(17);
    for (long step = 0; step <= steps; ++step) {
        std::array<double, 6> position{}, velocity{}, acceleration{};
        const double time = step * period;
        reference.at_time(time, position, velocity, acceleration);
        std::cout << time;
        for (int i = 0; i < 6; ++i) std::cout << ',' << position[i];
        for (int i = 0; i < 6; ++i) std::cout << ',' << velocity[i];
        for (int i = 0; i < 6; ++i) std::cout << ',' << acceleration[i];
        std::cout << '\n';
    }
}
