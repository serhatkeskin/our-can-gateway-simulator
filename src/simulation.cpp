#include "gateway/simulation.hpp"

#include <algorithm>
#include <deque>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace gateway {
namespace {

struct Pending {
    Frame frame;
    std::size_t record;
};

struct Channel {
    // All external releases are already eligible. Break equal-ID ties by release order.
    using Request = std::pair<unsigned, std::size_t>;
    std::priority_queue<Request, std::vector<Request>, std::greater<Request>> external;
    std::deque<Pending> forwarded;
    std::optional<std::size_t> receiving;
    Time available = 0;
    unsigned counter = 0;
};

constexpr Time never = std::numeric_limits<Time>::max();

Transmission send(Frame frame, Time now, Report &report, Time window) {
    const unsigned bits = encode(frame).bits;
    const Time bit_us = frame.bus == Bus::powertrain ? 2 : 4;
    const Time idle = now + bits * bit_us;
    report.busy_us[static_cast<unsigned>(frame.bus)] +=
        std::max(Time{0}, std::min(idle, window) - now);
    report.drained_at = std::max(report.drained_at, idle);
    return {std::move(frame), now, idle - 3 * bit_us, idle, bits};
}

void validate(const std::vector<Release> &traffic, Time window) {
    if (window <= 0 || window > 3'600'000'000LL || traffic.size() > 1'000'000)
        throw std::invalid_argument("Run limited to one hour and one million releases");
    Time last = 0;
    for (const auto &release : traffic) {
        const auto &f = release.frame;
        if (f.bus != Bus::body && f.bus != Bus::powertrain)
            throw std::invalid_argument("Invalid bus");
        if (release.at < last || release.at >= window)
            throw std::invalid_argument("Releases must be ordered within the window");
        if ((f.bus == Bus::body && f.id == 0x320) || (f.bus == Bus::powertrain && f.id == 0x180))
            throw std::invalid_argument("External sender uses a gateway-owned ID");
        last = release.at;
    }
}

} // namespace

Report simulate(const std::vector<Release> &traffic, Time window, bool routing) {
    validate(traffic, window);
    Report report;
    report.records.reserve(traffic.size());
    Gateway gateway;
    std::array<Channel, 2> channels;
    std::size_t cursor = 0;
    auto arrival = [&] { return cursor < traffic.size() ? traffic[cursor].at : never; };
    auto received = [&](const Pending &p) { return report.records[p.record].source.eof; };

    for (Time now = arrival(); now != never;) {
        // Expiration at the deadline frees space before any simultaneous ingress.
        for (auto &ch : channels) {
            auto &queue = ch.forwarded;
            while (!queue.empty() && received(queue.front()) + max_age_us <= now) {
                report.records[queue.front().record].outcome = Outcome::expired;
                queue.pop_front();
            }
        }
        for (auto &ch : channels) {
            if (!ch.receiving)
                continue;
            const auto index = *ch.receiving;
            auto &record = report.records[index];
            if (record.source.eof != now)
                continue;
            ch.receiving.reset();
            auto result = gateway.receive(record.source.frame, now);
            record.decision = result.decision;
            if (!result.output)
                continue;
            auto &queue = channels[static_cast<unsigned>(result.output->bus)].forwarded;
            if (queue.size() == queue_capacity)
                record.outcome = Outcome::overflow;
            else
                queue.push_back({std::move(*result.output), index});
        }
        while (arrival() == now) {
            const auto &frame = traffic[cursor].frame;
            channels[static_cast<unsigned>(frame.bus)].external.emplace(frame.id, cursor++);
        }

        Time next = arrival();
        for (auto &ch : channels) {
            auto &queue = ch.forwarded;
            auto ready = [&] {
                return !queue.empty() && received(queue.front()) + processing_us <= now;
            };
            if (ch.available <= now) {
                if (ready() &&
                    (ch.external.empty() || queue.front().frame.id < ch.external.top().first)) {
                    auto &record = report.records[queue.front().record];
                    Frame frame = protect(std::move(queue.front().frame), ch.counter);
                    ch.counter = (ch.counter + 1) % 16;
                    queue.pop_front();
                    record.destination = send(std::move(frame), now, report, window);
                    record.outcome = Outcome::delivered;
                    ch.available = record.destination->idle;
                } else if (!ch.external.empty()) {
                    const auto &release = traffic[ch.external.top().second];
                    ch.external.pop();
                    if (routing)
                        ch.receiving = report.records.size();
                    auto source = send(release.frame, now, report, window);
                    ch.available = source.idle;
                    report.records.push_back({release.at, std::move(source), Decision::filtered,
                                              Outcome::stopped, std::nullopt});
                }
            }

            if (ch.receiving)
                next = std::min(next, report.records[*ch.receiving].source.eof);
            if (!ch.external.empty())
                next = std::min(next, ch.available);
            if (!queue.empty()) {
                const Time rx = received(queue.front());
                next =
                    std::min({next, rx + max_age_us, std::max(ch.available, rx + processing_us)});
            }
        }
        now = next;
    }
    return report;
}

} // namespace gateway
