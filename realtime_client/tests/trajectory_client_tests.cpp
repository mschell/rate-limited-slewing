#include "trajectory_client.hpp"

#include <array>
#include <cassert>
#include <cstddef>

using namespace realtime_trajectory;

namespace {

Profile example_profile() {
    return {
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
}

void test_phase_samples() {
    PreparedProfile prepared{};
    assert(prepare(example_profile(), prepared));

    State state = sample_at(prepared, 500'000'000);
    assert(state.position_q16 == 8'192);
    assert(state.velocity_q16_per_s == 32'768);
    assert(state.acceleration_q16_per_s2 == 65'536);

    state = sample_at(prepared, 5'000'000'000);
    assert(state.position_q16 == 294'912);
    assert(state.velocity_q16_per_s == 65'536);
    assert(state.acceleration_q16_per_s2 == 0);

    state = sample_at(prepared, 10'500'000'000);
    assert(state.position_q16 == 647'168);
    assert(state.velocity_q16_per_s == 32'768);
    assert(state.acceleration_q16_per_s2 == -65'536);

    state = sample_at(prepared, 11'000'000'000);
    assert(state.position_q16 == 655'360);
    assert(state.velocity_q16_per_s == 0);
    assert(state.acceleration_q16_per_s2 == 0);
}

void test_wire_round_trip() {
    const Profile expected = example_profile();
    std::array<std::byte, kProfileSize> bytes{};
    assert(encode_profile_le(expected, bytes));

    Profile decoded{};
    assert(decode_profile_le(bytes, decoded));
    assert(decoded.start_position_q16 == expected.start_position_q16);
    assert(decoded.start_velocity_q16_per_s == expected.start_velocity_q16_per_s);
    assert(decoded.target_position_q16 == expected.target_position_q16);
    assert(decoded.max_velocity_q16_per_s == expected.max_velocity_q16_per_s);
    assert(decoded.max_acceleration_q16_per_s2 == expected.max_acceleration_q16_per_s2);
    assert(decoded.signed_acceleration_q16_per_s2 == expected.signed_acceleration_q16_per_s2);
    assert(decoded.acceleration_end_time_ns == expected.acceleration_end_time_ns);
    assert(decoded.cruise_end_time_ns == expected.cruise_end_time_ns);
    assert(decoded.duration_ns == expected.duration_ns);
}

void test_invalid_profile_rejected() {
    Profile invalid = example_profile();
    PreparedProfile prepared{};

    invalid.cruise_end_time_ns = invalid.duration_ns + 1;
    assert(!prepare(invalid, prepared));

    invalid = example_profile();
    invalid.max_velocity_q16_per_s = kMaximumVelocityQ16PerS;
    assert(!prepare(invalid, prepared));

    invalid = example_profile();
    invalid.max_acceleration_q16_per_s2 = kMaximumAccelerationQ16PerS2 + 1;
    invalid.signed_acceleration_q16_per_s2 = invalid.max_acceleration_q16_per_s2;
    assert(!prepare(invalid, prepared));

    invalid = example_profile();
    invalid.target_position_q16 = kMaximumPositionQ16 + 1;
    assert(!prepare(invalid, prepared));

    invalid = example_profile();
    invalid.duration_ns = kMaximumDurationNs;
    assert(!prepare(invalid, prepared));
}

void test_rounding_and_fractional_acceleration() {
    assert(round_divide<2>(1) == 1);
    assert(round_divide<2>(-1) == -1);
    assert(round_divide<4>(5) == 1);
    assert(round_divide<4>(-5) == -1);

    std::int64_t displacement = acceleration_displacement(65'536, 1'500'000'000);
    assert(displacement == 73'728);
    displacement = acceleration_displacement(-65'536, 1'500'000'000);
    assert(displacement == -73'728);
}

void test_maximum_bound_intermediates_fit() {
    const std::int64_t maximum_time = kMaximumDurationNs - 1;
    const std::int64_t maximum_velocity = kMaximumVelocityQ16PerS - 1;
    const std::int64_t linear = linear_displacement(maximum_velocity, maximum_time);
    const std::int64_t accelerated = acceleration_displacement(
        kMaximumAccelerationQ16PerS2, maximum_time);

    assert(linear > 0);
    assert(accelerated > linear);
}

void test_zero_acceleration_phase_starts_in_braking() {
    const Profile profile{
        0,
        65'536,
        32'768,
        65'536,
        65'536,
        65'536,
        0,
        0,
        1'000'000'000,
    };
    PreparedProfile prepared{};
    assert(prepare(profile, prepared));

    const State state = sample_at(prepared, 0);
    assert(state.position_q16 == 0);
    assert(state.velocity_q16_per_s == 65'536);
    assert(state.acceleration_q16_per_s2 == -65'536);
}

}  // namespace

int main() {
    test_phase_samples();
    test_wire_round_trip();
    test_invalid_profile_rejected();
    test_zero_acceleration_phase_starts_in_braking();
    test_rounding_and_fractional_acceleration();
    test_maximum_bound_intermediates_fit();
}