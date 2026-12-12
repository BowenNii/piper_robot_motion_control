#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include <ruckig/ruckig.hpp>

int main(int argc, char** argv) {
    if (argc != 6) {
        std::cerr << "Expected start, goal, velocity limit, acceleration limit, jerk limit\n";
        return 2;
    }

    constexpr double period = 0.005;
    ruckig::Ruckig<1> generator(period);
    ruckig::InputParameter<1> input;
    input.current_position = {std::stod(argv[1])};
    input.target_position = {std::stod(argv[2])};
    input.max_velocity = {std::stod(argv[3])};
    input.max_acceleration = {std::stod(argv[4])};
    input.max_jerk = {std::stod(argv[5])};
    input.duration_discretization = ruckig::DurationDiscretization::Discrete;

    ruckig::Trajectory<1> reference;
    if (generator.calculate(input, reference) < 0) {
        std::cerr << "Ruckig could not calculate the reference\n";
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
        std::array<double, 1> position{}, velocity{}, acceleration{};
        const double time = step * period;
        reference.at_time(time, position, velocity, acceleration);
        std::cout << time << ',' << position[0] << ',' << velocity[0] << ',' << acceleration[0] << '\n';
    }
}
