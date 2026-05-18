#include "scenario.hpp"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace gateway {
namespace {
const char *name(Bus bus) {
    return bus == Bus::powertrain ? "powertrain" : "body";
}

const char *status(const Record &r) {
    switch (r.decision) {
    case Decision::filtered:
        return "filtered";
    case Decision::length:
        return "length";
    case Decision::crc:
        return "crc";
    case Decision::format:
        return "format";
    case Decision::duplicate:
        return "duplicate";
    case Decision::stale:
        return "stale";
    case Decision::gap:
        return "gap";
    case Decision::range:
        return "range";
    case Decision::accepted:
        break;
    }
    switch (r.outcome) {
    case Outcome::overflow:
        return "overflow";
    case Outcome::expired:
        return "expired";
    case Outcome::delivered:
        return "delivered";
    case Outcome::stopped:
        throw std::logic_error("Accepted frame still pending after drain");
    }
    throw std::logic_error("Unknown outcome");
}

std::string fields(const Transmission &tx) {
    std::ostringstream s;
    s << name(tx.frame.bus) << ',' << std::hex << std::uppercase << std::setfill('0')
      << std::setw(3) << tx.frame.id << ',';
    for (Byte b : tx.frame.data)
        s << std::setw(2) << unsigned(b);
    s << std::dec << ',' << tx.sof << ',' << tx.eof << ',' << tx.bits;
    return s.str();
}
} // namespace

void trace(const Report &report, const std::string &path) {
    std::ofstream out(path);
    if (!out)
        throw std::runtime_error("Cannot open " + path);
    out << "release_us,src_bus,src_id,src_data,src_sof_us,src_eof_us,src_bits,status,"
           "dst_bus,dst_id,dst_data,dst_sof_us,dst_eof_us,dst_bits,wait_us,latency_us\n";
    for (const auto &r : report.records) {
        out << r.release << ',' << fields(r.source) << ',' << status(r);
        if (r.destination) {
            const auto &dst = *r.destination;
            out << ',' << fields(dst) << ',' << dst.sof - r.source.eof - processing_us << ','
                << dst.eof - r.source.eof;
        } else {
            out << ",,,,,,,,";
        }
        out << '\n';
    }
    out.close();
    if (!out)
        throw std::runtime_error("Write failed for " + path);
}

void summarize(const Report &report, const std::array<Time, 2> &baseline, Time window) {
    std::cout << "Window " << window << " us | " << report.records.size()
              << " releases | last bus idle at " << report.drained_at << " us\n";
    std::map<std::string, unsigned> counts;
    std::array<std::vector<Time>, 2> latencies;
    for (const auto &r : report.records) {
        ++counts[status(r)];
        if (r.destination)
            latencies[static_cast<unsigned>(r.source.frame.bus)].push_back(r.destination->eof -
                                                                           r.source.eof);
    }
    for (const auto &item : counts)
        std::cout << item.first << '=' << item.second << ' ';
    std::cout << "\n\nBus load       off (%)    on (%)  delta (pp)\n"
              << std::fixed << std::setprecision(3);
    for (unsigned i = 0; i < 2; ++i) {
        std::cout << std::left << std::setw(12) << name(static_cast<Bus>(i)) << std::right
                  << std::setw(10) << baseline[i] * 100.0 / window << std::setw(10)
                  << report.busy_us[i] * 100.0 / window << std::setw(12)
                  << (report.busy_us[i] - baseline[i]) * 100.0 / window << '\n';
    }
    std::cout << "\nEOF to EOF (us)          count     min     p50     p95     max\n";
    for (unsigned i = 0; i < 2; ++i) {
        auto &v = latencies[i];
        std::sort(v.begin(), v.end());
        std::cout << name(static_cast<Bus>(i)) << " -> " << name(static_cast<Bus>(1 - i))
                  << std::setw(12) << v.size();
        if (!v.empty()) {
            auto percentile = [&](unsigned p) { return v[(v.size() * p - 1) / 100]; };
            std::cout << std::setw(8) << v.front() << std::setw(8) << percentile(50) << std::setw(8)
                      << percentile(95) << std::setw(8) << v.back();
        }
        std::cout << '\n';
    }
}
} // namespace gateway
