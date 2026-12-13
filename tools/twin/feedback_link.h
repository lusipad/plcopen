#pragma once

#include "servo_response.h"

#include <cstdint>

namespace plcopen::tools::twin
{

// SIM-3 / KB-113: sampling and delivery are separate from mechanical integration.
std::optional<std::int32_t> encoder_counts(double radians, double counts_per_rad);

struct FeedbackLink
{
    int delay_ms = 0;
    int max_age_ms = 0;
    double counts_per_rad = 4096;
    std::array<int, EndMs + 1> jitter_ms{};
    std::array<bool, EndMs + 1> drop{};
};

enum class Delivery
{
    accepted,
    dropped,
    outside,
    expired,
    reordered,
    merged
};

struct Reading
{
    int source_tick;
    std::int32_t counts;
    double angle;
};

struct Peaks
{
    int age_ms = 0;
    double quantization_rad = 0;
    double observation_rad = 0;
};

struct Feedback
{
    std::array<Delivery, EndMs + 1> emitted{};
    std::array<std::optional<Reading>, EndMs + 1> received{};
    int longest_gap_ms = 0;
    std::optional<Peaks> peaks;
    std::optional<int> confirmed_ms;
};

bool simulate_feedback(const FeedbackLink &link, const Series &load, Feedback &out);
bool write_feedback_comparison(std::ostream &out, bool trace);

} // namespace plcopen::tools::twin
