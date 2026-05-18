#include "gateway/can.hpp"

#include <stdexcept>
#include <utility>

namespace gateway {

Wire encode(const Frame &frame) {
    if (frame.id > 0x7ff || frame.data.size() > 8)
        throw std::invalid_argument("Expected a standard Classical CAN data frame");

    // Feed the unstuffed prefix into CRC-15. Count runs on the stuffed stream.
    unsigned crc = 0, stuff = 0, run = 0, previous = 0;
    auto emit = [&](unsigned value, int width, bool feed = true) {
        while (width > 0) {
            unsigned bit = (value >> --width) & 1;
            if (feed) {
                unsigned feedback = (crc >> 14) ^ bit;
                crc = ((crc << 1) & 0x7fff) ^ (feedback ? 0x4599 : 0);
            }
            run = bit == previous ? run + 1 : 1;
            previous = bit;
            if (run == 5) {
                ++stuff;
                previous ^= 1;
                run = 1;
            }
        }
    };
    emit(0, 1);
    emit(frame.id, 11);
    emit(0, 3); // RTR, IDE, r0
    const auto dlc = static_cast<unsigned>(frame.data.size());
    emit(dlc, 4);
    for (Byte byte : frame.data)
        emit(byte, 8);
    emit(crc, 15, false);
    return {crc, stuff, 47 + 8 * dlc + stuff};
}

Byte crc8(const Bytes &data) {
    Byte crc = 0xff;
    for (Byte byte : data) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i)
            crc = static_cast<Byte>((crc << 1) ^ ((crc & 0x80) ? 0x1d : 0));
    }
    return crc ^ 0xff;
}

namespace {
Byte checksum(const Frame &frame) {
    Bytes input{static_cast<Byte>(frame.id >> 8), static_cast<Byte>(frame.id),
                static_cast<Byte>(frame.data.size() + 1)};
    input.insert(input.end(), frame.data.begin(), frame.data.end());
    return crc8(input);
}

Result reject(Decision decision) {
    return {decision, std::nullopt};
}
} // namespace

Frame protect(Frame frame, unsigned counter) {
    if (frame.id > 0x7ff || frame.data.size() > 6 || counter > 15)
        throw std::invalid_argument("Invalid E2E input");
    frame.data.push_back(static_cast<Byte>(counter));
    frame.data.push_back(checksum(frame));
    return frame;
}

Result Gateway::receive(const Frame &frame, Time eof) {
    const bool speed = frame.bus == Bus::powertrain && frame.id == 0x120;
    const bool climate = frame.bus == Bus::body && frame.id == 0x250;
    if (!speed && !climate)
        return reject(Decision::filtered);
    const auto &data = frame.data;
    if (data.size() != (speed ? 7u : 4u))
        return reject(Decision::length);
    Frame prefix = frame;
    prefix.data.pop_back();
    if (checksum(prefix) != data.back())
        return reject(Decision::crc);
    const unsigned counter = prefix.data.back();
    if (counter > 15)
        return reject(Decision::format);

    auto &seq = speed ? speed_ : climate_;
    if (seq.last && eof - seq.updated < 100'000) {
        const unsigned delta = (counter + 16 - *seq.last) % 16;
        if (delta == 0)
            return reject(Decision::duplicate);
        if (delta >= 8)
            return reject(Decision::stale);
        if (delta > 1) {
            seq = {counter, eof};
            return reject(Decision::gap);
        }
    }
    // A valid envelope consumes its counter even if the signal is out of range.
    seq = {counter, eof};
    if (speed) {
        const int centi_kph = data[0] | (data[1] << 8);
        const int rpm = data[2] | (data[3] << 8);
        if (centi_kph > 30000 || rpm > 9000 || data[4] > 1)
            return reject(Decision::range);
        const int deci_kph = (centi_kph + 5) / 10;
        return {Decision::accepted,
                Frame{Bus::body,
                      0x320,
                      {static_cast<Byte>(deci_kph >> 8), static_cast<Byte>(deci_kph), data[4]}}};
    }

    if (data[0] > 120 || data[1] > 7)
        return reject(Decision::range);
    const auto deci_c = static_cast<std::uint16_t>((data[0] - 40) * 10);
    return {Decision::accepted, Frame{Bus::powertrain,
                                      0x180,
                                      {static_cast<Byte>(data[1] != 0), static_cast<Byte>(deci_c),
                                       static_cast<Byte>(deci_c >> 8)}}};
}

} // namespace gateway
