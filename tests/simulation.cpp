#include "gateway/simulation.hpp"
#include "check.hpp"

#include <algorithm>
#include <iostream>

using namespace gateway;

namespace {
constexpr auto pt = Bus::powertrain;
constexpr auto body = Bus::body;
const Frame speed{pt, 0x120, {0x39, 0x30, 0xc4, 0x09, 1}};
const Frame climate{body, 0x250, {35, 3}};

void arbitration() {
    auto result = simulate({{0, {pt, 0x500, {1}}},
                            {0, {pt, 0x400, {}}},
                            {0, {body, 0x700, {}}},
                            {0, {pt, 0x500, {2}}},
                            {1, {pt, 1, {}}}},
                           20, true);
    CHECK(result.records.size() == 5);
    const auto &r = result.records;
    CHECK(r[0].source.frame.id == 0x400 && r[0].source.sof == 0);
    CHECK(r[1].source.frame.id == 0x700 && r[1].source.sof == 0);
    CHECK(r[2].source.frame.id == 1 && r[2].source.sof == r[0].source.eof + 6);
    CHECK(r[3].source.frame.data[0] == 1 && r[4].source.frame.data[0] == 2);
    CHECK(result.busy_us[0] == 20 && result.busy_us[1] == 20);
    CHECK(result.drained_at == r.back().source.idle);
}

void latency_and_load() {
    std::vector<Release> input{{0, protect(speed, 9)}, {0, protect(climate, 3)}};
    auto off = simulate(input, 10000, false);
    auto on = simulate(input, 10000, true);
    CHECK(on.records.size() == 2);
    for (unsigned i = 0; i < 2; ++i) {
        const auto &r = on.records[i];
        const auto &other = on.records[1 - i].source;
        CHECK(r.destination && r.outcome == Outcome::delivered);
        const auto &dst = *r.destination;
        CHECK(dst.sof == std::max(other.idle, r.source.eof + processing_us));
        CHECK(dst.eof - dst.sof == (dst.bits - 3) * (i == 0 ? 4 : 2));
        CHECK(off.busy_us[i] == r.source.idle);
        CHECK(on.busy_us[1 - i] - off.busy_us[1 - i] == dst.idle - dst.sof);
        CHECK(dst.frame.data[3] == 0);
    }
    const Time eligible = on.records[0].source.eof + processing_us;
    input[1] = {eligible, {body, 0x100, {}}};
    auto clash = simulate(input, eligible + 1, true);
    CHECK(clash.records[0].destination->sof == clash.records[1].source.idle);
    CHECK(clash.busy_us[1] == 1);
    input[1].frame.id = 0x600;
    auto wins = simulate(input, eligible + 1, true);
    CHECK(wins.records[0].destination->sof == eligible);
    CHECK(wins.records[1].source.sof == wins.records[0].destination->idle);
}

void overload() {
    std::vector<Release> traffic;
    for (unsigned i = 0; i < 8; ++i)
        traffic.push_back({0, protect(speed, i)});
    for (int i = 0; i < 14; ++i)
        traffic.push_back({0, {body, 0x10, Bytes(8)}});
    traffic.push_back({8000, protect(speed, 8)});
    auto run = simulate(traffic, 10000, true);
    int expired = 0, overflow = 0;
    for (auto &r : run.records) {
        expired += r.outcome == Outcome::expired;
        overflow += r.outcome == Outcome::overflow;
    }
    CHECK(expired == 4 && overflow == 4);
    CHECK(run.records.back().destination && run.records.back().destination->frame.data[3] == 0);
}

void fault_recovery() {
    std::vector<Release> traffic;
    for (unsigned i = 0; i < 36; ++i)
        traffic.push_back({i * 1000, protect(speed, i % 16)});
    traffic[1].frame.data[0] ^= 1;
    traffic[4].frame = traffic[3].frame;
    auto run = simulate(traffic, 36000, true);
    CHECK(run.records[1].decision == Decision::crc);
    CHECK(run.records[2].decision == Decision::gap);
    CHECK(run.records[4].decision == Decision::duplicate);
    CHECK(run.records[5].decision == Decision::gap);
    unsigned count = 0;
    for (const auto &r : run.records) {
        CHECK(r.destination.has_value() == (r.decision == Decision::accepted));
        if (r.destination) {
            Frame expected = protect({body, 0x320, {4, 0xd3, 1}}, count++ % 16);
            CHECK(r.destination->frame.data == expected.data);
        }
    }
    CHECK(count == 32);
}
} // namespace

int main() try {
    arbitration();
    latency_and_load();
    overload();
    fault_recovery();
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
