#pragma once

#include "gateway/simulation.hpp"
#include <string>

namespace gateway {

struct Scenario {
    Time window;
    std::vector<Release> traffic;
};

Scenario read_scenario(const std::string &path);
void summarize(const Report &report, const std::array<Time, 2> &baseline, Time window);
void trace(const Report &report, const std::string &path);

} // namespace gateway
