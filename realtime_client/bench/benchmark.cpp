#include "trajectory_client.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string_view>
#include <vector>

namespace {

using namespace realtime_trajectory;
using Clock = std::chrono::steady_clock;

constexpr std::size_t kQueryCount = 4096;
constexpr std::uint64_t kDefaultRepetitions = 4096;

struct FloatingProfile {
    double start_position;
    double start_velocity;
    double target_position;
    double acceleration;
    double acceleration_end_time;
    double cruise_end_time;
    double duration;
    std::int64_t duration_ns;
    double acceleration_end_position;
    double peak_velocity;
    double cruise_end_position;
};

std::int64_t to_q16(double value) {
    return static_cast<std::int64_t>(std::llround(value * kQ16One));
}

FloatingProfile make_floating_profile(const Profile& profile,
                                      const PreparedProfile& prepared) {
    constexpr double position_scale = 1.0 / static_cast<double>(kQ16One);
    constexpr double seconds_per_ns = 1.0 / static_cast<double>(kNanosecondsPerSecond);
    const double t1 = static_cast<double>(profile.acceleration_end_time_ns) * seconds_per_ns;
    const double t2 = static_cast<double>(profile.cruise_end_time_ns) * seconds_per_ns;
    return {
        static_cast<double>(profile.start_position_q16) * position_scale,
        static_cast<double>(profile.start_velocity_q16_per_s) * position_scale,
        static_cast<double>(profile.target_position_q16) * position_scale,
        static_cast<double>(profile.signed_acceleration_q16_per_s2) * position_scale,
        t1,
        t2,
        static_cast<double>(profile.duration_ns) * seconds_per_ns,
        profile.duration_ns,
        static_cast<double>(prepared.acceleration_end_position_q16) * position_scale,
        static_cast<double>(prepared.peak_velocity_q16_per_s) * position_scale,
        static_cast<double>(prepared.cruise_end_position_q16) * position_scale,
    };
}

State sample_floating(const FloatingProfile& profile, std::int64_t time_ns) {
    const std::int64_t clamped_time = std::clamp<std::int64_t>(
        time_ns, 0, profile.duration_ns);
    const double time = static_cast<double>(clamped_time) * (1.0 / 1.0e9);
    if (time >= profile.duration) {
        return {to_q16(profile.target_position), 0, 0};
    }
    if (time < profile.acceleration_end_time) {
        const double position = profile.start_position + profile.start_velocity * time
            + 0.5 * profile.acceleration * time * time;
        const double velocity = profile.start_velocity + profile.acceleration * time;
        return {to_q16(position), to_q16(velocity), to_q16(profile.acceleration)};
    }
    if (time < profile.cruise_end_time) {
        const double cruise_time = time - profile.acceleration_end_time;
        const double position = profile.acceleration_end_position
            + profile.peak_velocity * cruise_time;
        return {to_q16(position), to_q16(profile.peak_velocity), 0};
    }
    const double braking_time = time - profile.cruise_end_time;
    const double position = profile.cruise_end_position
        + profile.peak_velocity * braking_time
        - 0.5 * profile.acceleration * braking_time * braking_time;
    const double velocity = profile.peak_velocity - profile.acceleration * braking_time;
    return {to_q16(position), to_q16(velocity), to_q16(-profile.acceleration)};
}

std::uint64_t parse_repetitions(int argc, char** argv) {
    if (argc < 2) {
        return kDefaultRepetitions;
    }
    std::uint64_t repetitions = 0;
    const std::string_view input(argv[1]);
    const auto [end, error] = std::from_chars(input.data(), input.data() + input.size(), repetitions);
    if (error != std::errc{} || end != input.data() + input.size() || repetitions == 0) {
        std::cerr << "usage: trajectory_client_benchmark [positive-repetitions]\n";
        std::exit(2);
    }
    return repetitions;
}

template <typename Sampler>
void run_benchmark(const char* label,
                   const std::vector<std::int64_t>& query_times,
                   std::uint64_t repetitions,
                   Sampler sampler) {
    std::uint64_t checksum = 0;
    const auto start = Clock::now();
    for (std::uint64_t repetition = 0; repetition < repetitions; ++repetition) {
        for (const std::int64_t time_ns : query_times) {
            const State state = sampler(time_ns);
            checksum += static_cast<std::uint64_t>(state.position_q16);
        }
    }
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now() - start).count();
    const std::uint64_t samples = repetitions * query_times.size();
    const double ns_per_sample = static_cast<double>(elapsed) / static_cast<double>(samples);
    std::cout << label << ": " << ns_per_sample << " ns/sample, checksum=" << checksum << '\n';
}

std::int64_t absolute_difference(std::int64_t left, std::int64_t right) {
    return left >= right ? left - right : right - left;
}

}  // namespace

int main(int argc, char** argv) {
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
        std::cerr << "benchmark profile is invalid\n";
        return 1;
    }
    const FloatingProfile floating_profile = make_floating_profile(profile, prepared);

    std::vector<std::int64_t> query_times(kQueryCount);
    std::uint64_t random_state = 0x9e3779b97f4a7c15ULL;
    for (std::int64_t& time_ns : query_times) {
        random_state ^= random_state << 13;
        random_state ^= random_state >> 7;
        random_state ^= random_state << 17;
        time_ns = static_cast<std::int64_t>(random_state % profile.duration_ns);
    }

    std::int64_t max_position_error = 0;
    std::int64_t max_velocity_error = 0;
    std::int64_t max_acceleration_error = 0;
    for (const std::int64_t time_ns : query_times) {
        const State integer_state = sample_at(prepared, time_ns);
        const State floating_state = sample_floating(floating_profile, time_ns);
        max_position_error = std::max(
            max_position_error,
            absolute_difference(integer_state.position_q16, floating_state.position_q16));
        max_velocity_error = std::max(
            max_velocity_error,
            absolute_difference(integer_state.velocity_q16_per_s,
                                floating_state.velocity_q16_per_s));
        max_acceleration_error = std::max(
            max_acceleration_error,
            absolute_difference(integer_state.acceleration_q16_per_s2,
                                floating_state.acceleration_q16_per_s2));
    }

    const std::uint64_t repetitions = parse_repetitions(argc, argv);
    std::cout << "queries per pass: " << query_times.size()
              << ", repetitions: " << repetitions
              << ", total samples per method: " << repetitions * query_times.size() << '\n';
    std::cout << "max integer-vs-float output error (Q16 units): position="
              << max_position_error << ", velocity=" << max_velocity_error
              << ", acceleration=" << max_acceleration_error << '\n';

    run_benchmark("int64 Q16", query_times, repetitions,
                  [&prepared](std::int64_t time_ns) {
                      return sample_at(prepared, time_ns);
                  });
    run_benchmark("double reference", query_times, repetitions,
                  [&floating_profile](std::int64_t time_ns) {
                      return sample_floating(floating_profile, time_ns);
                  });
}