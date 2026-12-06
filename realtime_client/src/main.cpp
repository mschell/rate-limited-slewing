#include "trajectory_client.hpp"

#include <iostream>

int main() {
    using namespace realtime_trajectory;

    const Profile profile{
        0,
        0,
        655'360,
        65'536,
        65'536,
        65'536,
        1'000'000'000,
        10'000'000'000,
        11'000'000'000,
    };

    PreparedProfile prepared{};
    if (!prepare(profile, prepared)) {
        std::cerr << "invalid trajectory profile\n";
        return 1;
    }

    const State state = sample_at(prepared, 5'000'000'000);

    std::cout << "position_q16=" << state.position_q16
              << " velocity_q16_per_s=" << state.velocity_q16_per_s
              << " acceleration_q16_per_s2=" << state.acceleration_q16_per_s2
              << '\n';
    return 0;
}