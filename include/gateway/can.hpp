#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace gateway {

using Byte = std::uint8_t;
using Bytes = std::vector<Byte>;
using Time = std::int64_t;
enum class Bus { powertrain, body };

struct Frame {
    Bus bus;
    unsigned id;
    Bytes data;
};

struct Wire {
    unsigned crc15;
    unsigned stuff_bits;
    unsigned bits; // SOF through intermission
};

Wire encode(const Frame &frame);
Byte crc8(const Bytes &data);
Frame protect(Frame frame, unsigned counter);

enum class Decision { filtered, length, crc, format, duplicate, stale, gap, range, accepted };

struct Result {
    Decision decision;
    std::optional<Frame> output; // application bytes, protected at transmission
};

class Gateway {
  public:
    Result receive(const Frame &frame, Time eof);

  private:
    struct Sequence {
        std::optional<unsigned> last;
        Time updated = 0;
    };
    Sequence speed_, climate_;
};

} // namespace gateway
