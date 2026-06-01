#include "scenario.hpp"

#include <algorithm>
#include <charconv>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace gateway {
namespace {
Time number(std::string_view text, Time limit, int base = 10) {
    std::uint64_t value = 0;
    auto end = text.data() + text.size();
    auto result = std::from_chars(text.data(), end, value, base);
    if (result.ec != std::errc{} || result.ptr != end || value > static_cast<std::uint64_t>(limit))
        throw std::invalid_argument("Invalid number or out of range '" + std::string(text) + "'");
    return static_cast<Time>(value);
}

void expand(const std::string &line, Scenario &scenario) {
    std::istringstream row(line);
    std::string start, period, bus, id, mode, hex;
    if (!std::getline(row, start, ',') || !std::getline(row, period, ',') ||
        !std::getline(row, bus, ',') || !std::getline(row, id, ',') ||
        !std::getline(row, mode, ',') || !std::getline(row, hex))
        throw std::invalid_argument("Expected six fields");
    const Time first = number(start, scenario.window - 1);
    const Time step = number(period, 3'600'000'000LL);
    if (bus != "powertrain" && bus != "body")
        throw std::invalid_argument("Unknown bus " + bus);
    Frame input{bus == "body" ? Bus::body : Bus::powertrain,
                static_cast<unsigned>(number(id, 0x7ff, 16)),
                {}};
    if (hex == "-")
        hex.clear();
    if (hex.size() % 2 || hex.size() > 16)
        throw std::invalid_argument("Expected up to eight whole bytes");
    for (std::size_t i = 0; i < hex.size(); i += 2)
        input.data.push_back(static_cast<Byte>(number(hex.substr(i, 2), 255, 16)));

    unsigned counter = 0;
    bool damage = mode.rfind("corrupt:", 0) == 0;
    if (mode != "raw") {
        if (!damage && mode.rfind("e2e:", 0) != 0)
            throw std::invalid_argument("Expected raw, e2e:N or corrupt:N");
        counter = static_cast<unsigned>(number(mode.substr(mode.find(':') + 1), 15));
    }
    for (Time at = first; at < scenario.window; at += step) {
        if (scenario.traffic.size() == 1'000'000)
            throw std::invalid_argument("Too many releases");
        Frame frame = input;
        if (mode != "raw") {
            frame = protect(input, counter);
            counter = (counter + 1) % 16;
            if (damage)
                frame.data.back() ^= 1;
        }
        scenario.traffic.push_back({at, std::move(frame)});
        if (!step)
            break;
    }
}
} // namespace

Scenario read_scenario(const std::string &path) {
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("Cannot open " + path);
    Scenario scenario{};
    std::string line;
    unsigned n = 0;
    while (std::getline(file, line)) {
        ++n;
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty() || line.front() == '#')
            continue;
        try {
            if (!scenario.window) {
                if (line.rfind("window_us=", 0) != 0)
                    throw std::invalid_argument("Expected window_us=...");
                scenario.window = number(line.substr(10), 3'600'000'000LL);
                if (!scenario.window)
                    throw std::invalid_argument("Window must be positive");
            } else {
                expand(line, scenario);
            }
        } catch (const std::invalid_argument &ex) {
            throw std::invalid_argument(path + ":" + std::to_string(n) + ": " + ex.what());
        }
    }
    if (file.bad())
        throw std::runtime_error("Read failed for " + path);
    if (scenario.traffic.empty())
        throw std::invalid_argument("No traffic in " + path);
    std::stable_sort(scenario.traffic.begin(), scenario.traffic.end(),
                     [](auto &a, auto &b) { return a.at < b.at; });
    return scenario;
}
} // namespace gateway
