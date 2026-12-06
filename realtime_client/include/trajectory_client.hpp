#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace realtime_trajectory {

inline constexpr std::size_t kProfileSize = 72;
inline constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
inline constexpr std::int64_t kQ16One = 65'536;
inline constexpr std::int64_t kMaximumPositionQ16 = 5'000 * kQ16One;
inline constexpr std::int64_t kMaximumVelocityQ16PerS = 1'000 * kQ16One;
inline constexpr std::int64_t kMaximumAccelerationQ16PerS2 = 500 * kQ16One;
inline constexpr std::int64_t kMaximumDurationNs = 86'400 * kNanosecondsPerSecond;

struct Profile {
    std::int64_t start_position_q16;
    std::int64_t start_velocity_q16_per_s;
    std::int64_t target_position_q16;
    std::int64_t max_velocity_q16_per_s;
    std::int64_t max_acceleration_q16_per_s2;
    std::int64_t signed_acceleration_q16_per_s2;
    std::int64_t acceleration_end_time_ns;
    std::int64_t cruise_end_time_ns;
    std::int64_t duration_ns;
};

static_assert(std::is_standard_layout_v<Profile>);
static_assert(sizeof(Profile) == kProfileSize);

struct State {
    std::int64_t position_q16;
    std::int64_t velocity_q16_per_s;
    std::int64_t acceleration_q16_per_s2;
};

struct PreparedProfile {
    Profile profile;
    std::int64_t acceleration_end_position_q16;
    std::int64_t peak_velocity_q16_per_s;
    std::int64_t cruise_end_position_q16;
};

template <std::int64_t Denominator>
inline std::int64_t round_divide(std::int64_t numerator) noexcept {
    static_assert(Denominator > 0);
    const std::int64_t quotient = numerator / Denominator;
    const std::int64_t remainder = numerator % Denominator;
    constexpr std::int64_t threshold = Denominator / 2 + Denominator % 2;
    if (remainder >= threshold) {
        return quotient + 1;
    }
    if (remainder <= -threshold) {
        return quotient - 1;
    }
    return quotient;
}

inline std::int64_t linear_displacement(std::int64_t velocity_q16_per_s,
                                        std::int64_t elapsed_ns) noexcept {
    const std::int64_t seconds = elapsed_ns / kNanosecondsPerSecond;
    const std::int64_t remainder_ns = elapsed_ns % kNanosecondsPerSecond;
    return velocity_q16_per_s * seconds
        + round_divide<kNanosecondsPerSecond>(velocity_q16_per_s * remainder_ns);
}

inline std::int64_t acceleration_displacement(std::int64_t acceleration_q16_per_s2,
                                              std::int64_t elapsed_ns) noexcept {
    const std::int64_t seconds = elapsed_ns / kNanosecondsPerSecond;
    const std::int64_t remainder_ns = elapsed_ns % kNanosecondsPerSecond;
    const std::int64_t acceleration_seconds = acceleration_q16_per_s2 * seconds;
    const std::int64_t whole_numerator = acceleration_seconds * seconds;
    const std::int64_t whole_seconds = whole_numerator / 2;
    const std::int64_t whole_remainder = whole_numerator % 2;

    const std::int64_t cross_factor_whole =
        acceleration_seconds / kNanosecondsPerSecond;
    const std::int64_t cross_factor_remainder =
        acceleration_seconds % kNanosecondsPerSecond;
    const std::int64_t cross_fraction_numerator =
        cross_factor_remainder * remainder_ns;
    const std::int64_t cross_whole =
        cross_factor_whole * remainder_ns
        + cross_fraction_numerator / kNanosecondsPerSecond;
    const std::int64_t cross_remainder =
        cross_fraction_numerator % kNanosecondsPerSecond;

    const std::int64_t fractional_velocity_numerator =
        acceleration_q16_per_s2 * remainder_ns;
    const std::int64_t fractional_velocity =
        fractional_velocity_numerator / kNanosecondsPerSecond;
    const std::int64_t fractional_velocity_remainder =
        fractional_velocity_numerator % kNanosecondsPerSecond;
    const std::int64_t fractional_whole_numerator =
        fractional_velocity * remainder_ns;
    const std::int64_t fractional_whole =
        fractional_whole_numerator / (2 * kNanosecondsPerSecond);
    const std::int64_t fractional_whole_remainder =
        fractional_whole_numerator % (2 * kNanosecondsPerSecond);
    const std::int64_t fractional_remainder_numerator =
        fractional_velocity_remainder * remainder_ns;
    const std::int64_t fractional_remainder =
        fractional_remainder_numerator
        / (2 * kNanosecondsPerSecond * kNanosecondsPerSecond);
    const std::int64_t fractional_remainder_remainder =
        fractional_remainder_numerator
        % (2 * kNanosecondsPerSecond * kNanosecondsPerSecond);

    const std::int64_t combined_remainder =
        whole_remainder * kNanosecondsPerSecond * kNanosecondsPerSecond
        + cross_remainder * 2 * kNanosecondsPerSecond
        + fractional_whole_remainder * kNanosecondsPerSecond
        + fractional_remainder_remainder;
    return whole_seconds + cross_whole + fractional_whole + fractional_remainder
        + round_divide<2 * kNanosecondsPerSecond * kNanosecondsPerSecond>(combined_remainder);
}

inline bool valid_profile(const Profile& profile) noexcept {
    if (profile.start_position_q16 < -kMaximumPositionQ16
        || profile.start_position_q16 > kMaximumPositionQ16
        || profile.target_position_q16 < -kMaximumPositionQ16
        || profile.target_position_q16 > kMaximumPositionQ16
        || profile.max_velocity_q16_per_s <= 0
        || profile.max_velocity_q16_per_s >= kMaximumVelocityQ16PerS
        || profile.max_acceleration_q16_per_s2 <= 0
        || profile.max_acceleration_q16_per_s2 > kMaximumAccelerationQ16PerS2
        || profile.start_velocity_q16_per_s > profile.max_velocity_q16_per_s
        || profile.start_velocity_q16_per_s < -profile.max_velocity_q16_per_s) {
        return false;
    }
    if (profile.duration_ns < 0 || profile.duration_ns >= kMaximumDurationNs
        || profile.acceleration_end_time_ns < 0
        || profile.acceleration_end_time_ns > profile.cruise_end_time_ns
        || profile.cruise_end_time_ns > profile.duration_ns) {
        return false;
    }

    if (profile.duration_ns == 0) {
        return profile.start_position_q16 == profile.target_position_q16
            && profile.start_velocity_q16_per_s == 0
            && profile.signed_acceleration_q16_per_s2 == 0
            && profile.acceleration_end_time_ns == 0
            && profile.cruise_end_time_ns == 0;
    }

    return profile.signed_acceleration_q16_per_s2
            == profile.max_acceleration_q16_per_s2
        || profile.signed_acceleration_q16_per_s2
            == -profile.max_acceleration_q16_per_s2;
}

inline bool prepare(const Profile& profile, PreparedProfile& prepared) noexcept {
    if (!valid_profile(profile)) {
        return false;
    }

    const std::int64_t acceleration_end_position =
        profile.start_position_q16
        + linear_displacement(profile.start_velocity_q16_per_s,
                              profile.acceleration_end_time_ns)
        + acceleration_displacement(profile.signed_acceleration_q16_per_s2,
                                    profile.acceleration_end_time_ns);
    const std::int64_t peak_velocity =
        profile.start_velocity_q16_per_s
        + linear_displacement(profile.signed_acceleration_q16_per_s2,
                              profile.acceleration_end_time_ns);
    if (peak_velocity > profile.max_velocity_q16_per_s
        || peak_velocity < -profile.max_velocity_q16_per_s) {
        return false;
    }

    const std::int64_t cruise_end_position =
        acceleration_end_position
        + linear_displacement(
            peak_velocity,
            profile.cruise_end_time_ns - profile.acceleration_end_time_ns);

    prepared = {profile, acceleration_end_position, peak_velocity, cruise_end_position};
    return true;
}

inline State sample_at(const PreparedProfile& prepared, std::int64_t time_ns) noexcept {
    const Profile& profile = prepared.profile;
    if (time_ns < 0) {
        time_ns = 0;
    }
    if (time_ns == 0 && profile.duration_ns == 0) {
        return {profile.start_position_q16, 0, 0};
    }
    if (time_ns >= profile.duration_ns) {
        return {profile.target_position_q16, 0, 0};
    }

    if (time_ns < profile.acceleration_end_time_ns) {
        const std::int64_t position =
            profile.start_position_q16
            + linear_displacement(profile.start_velocity_q16_per_s, time_ns)
            + acceleration_displacement(profile.signed_acceleration_q16_per_s2, time_ns);
        const std::int64_t velocity =
            profile.start_velocity_q16_per_s
            + linear_displacement(profile.signed_acceleration_q16_per_s2, time_ns);
        return {position, velocity, profile.signed_acceleration_q16_per_s2};
    }

    if (time_ns < profile.cruise_end_time_ns) {
        const std::int64_t position =
            prepared.acceleration_end_position_q16
            + linear_displacement(
                prepared.peak_velocity_q16_per_s,
                time_ns - profile.acceleration_end_time_ns);
        return {position, prepared.peak_velocity_q16_per_s, 0};
    }

    const std::int64_t braking_time_ns = time_ns - profile.cruise_end_time_ns;
    const std::int64_t position =
        prepared.cruise_end_position_q16
        + linear_displacement(prepared.peak_velocity_q16_per_s, braking_time_ns)
        + acceleration_displacement(
            -profile.signed_acceleration_q16_per_s2, braking_time_ns);
    const std::int64_t velocity =
        prepared.peak_velocity_q16_per_s
        - linear_displacement(profile.signed_acceleration_q16_per_s2, braking_time_ns);
    return {position, velocity, -profile.signed_acceleration_q16_per_s2};
}

inline std::int64_t read_i64_le(const std::byte* bytes) noexcept {
    std::uint64_t bits = 0;
    for (unsigned int index = 0; index < 8; ++index) {
        bits |= static_cast<std::uint64_t>(std::to_integer<unsigned char>(bytes[index]))
            << (index * 8);
    }
    return std::bit_cast<std::int64_t>(bits);
}

inline void write_i64_le(std::int64_t value, std::byte* bytes) noexcept {
    const std::uint64_t bits = std::bit_cast<std::uint64_t>(value);
    for (unsigned int index = 0; index < 8; ++index) {
        bytes[index] = static_cast<std::byte>((bits >> (index * 8)) & 0xffU);
    }
}

inline bool decode_profile_le(std::span<const std::byte> bytes, Profile& profile) noexcept {
    if (bytes.size() != kProfileSize) {
        return false;
    }
    std::int64_t* fields[] = {
        &profile.start_position_q16,
        &profile.start_velocity_q16_per_s,
        &profile.target_position_q16,
        &profile.max_velocity_q16_per_s,
        &profile.max_acceleration_q16_per_s2,
        &profile.signed_acceleration_q16_per_s2,
        &profile.acceleration_end_time_ns,
        &profile.cruise_end_time_ns,
        &profile.duration_ns,
    };
    for (std::size_t index = 0; index < 9; ++index) {
        *fields[index] = read_i64_le(bytes.data() + index * 8);
    }
    return valid_profile(profile);
}

inline bool encode_profile_le(const Profile& profile, std::span<std::byte> bytes) noexcept {
    if (bytes.size() != kProfileSize || !valid_profile(profile)) {
        return false;
    }
    const std::int64_t fields[] = {
        profile.start_position_q16,
        profile.start_velocity_q16_per_s,
        profile.target_position_q16,
        profile.max_velocity_q16_per_s,
        profile.max_acceleration_q16_per_s2,
        profile.signed_acceleration_q16_per_s2,
        profile.acceleration_end_time_ns,
        profile.cruise_end_time_ns,
        profile.duration_ns,
    };
    for (std::size_t index = 0; index < 9; ++index) {
        write_i64_le(fields[index], bytes.data() + index * 8);
    }
    return true;
}

}  // namespace realtime_trajectory