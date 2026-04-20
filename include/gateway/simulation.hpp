#pragma once

#include "gateway/can.hpp"

#include <array>
#include <vector>

namespace gateway {

struct Release {
    Time at;
    Frame frame;
};

struct Transmission {
    Frame frame;
    Time sof;
    Time eof;
    Time idle; // first arbitration after intermission
    unsigned bits;
};

enum class Outcome { stopped, overflow, expired, delivered };

struct Record {
    Time release;
    Transmission source;
    Decision decision = Decision::filtered;
    Outcome outcome = Outcome::stopped;
    std::optional<Transmission> destination;
};

struct Report {
    std::array<Time, 2> busy_us{};
    std::vector<Record> records;
    Time drained_at = 0;
};

constexpr Time processing_us = 80;
constexpr Time max_age_us = 5000;
constexpr unsigned queue_capacity = 4;

// Load is clipped to [0, window). Records include the final drain.
Report simulate(const std::vector<Release>& traffic, Time window, bool routing);

} // namespace gateway
