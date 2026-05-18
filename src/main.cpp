#include "scenario.hpp"

#include <filesystem>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) try {
    using namespace gateway;
    if (argc < 2 || argc > 3 || std::string(argv[1]) == "--help") {
        std::cout << "Usage: can-gateway SCENARIO [TRACE.csv]\n";
        return argc == 2 ? 0 : 2;
    }
    const auto scenario = read_scenario(argv[1]);
    const auto baseline = simulate(scenario.traffic, scenario.window, false).busy_us;
    const auto routed = simulate(scenario.traffic, scenario.window, true);
    if (argc == 3) {
        if (std::filesystem::exists(argv[2]) && std::filesystem::equivalent(argv[1], argv[2]))
            throw std::invalid_argument("Trace would overwrite the scenario");
        trace(routed, argv[2]);
    }
    summarize(routed, baseline, scenario.window);
    return 0;
} catch (const std::exception &e) {
    std::cerr << "can-gateway: " << e.what() << '\n';
    return 1;
}
