#include "gateway/can.hpp"

#include "check.hpp"
#include <iostream>

using namespace gateway;

namespace {
constexpr auto pt = Bus::powertrain;
constexpr auto body = Bus::body;
const Frame speed{pt, 0x120, {0x39, 0x30, 0xc4, 0x09, 1}};
const Frame climate{body, 0x250, {35, 3}};

void wire_vectors() {
    // CRC from polynomial long division by 0xC599, stuffing counted on bit strings.
    auto empty = encode({pt, 0, {}});
    CHECK(empty.bits == 53 && empty.stuff_bits == 6 && empty.crc15 == 0);
    auto mixed = encode({pt, 0x123, {0x12, 0x34, 0x56, 0x78, 0x90, 0xab, 0xcd, 0xef}});
    CHECK(mixed.bits == 113 && mixed.stuff_bits == 2 && mixed.crc15 == 0x508c);
    auto zeros = encode({pt, 0x7ff, Bytes(8)});
    CHECK(zeros.bits == 126 && zeros.crc15 == 0x2a43);
    CHECK(encode({pt, 0x555, Bytes(8, 0x55)}).bits == 112);
    CHECK(crc8({'1', '2', '3', '4', '5', '6', '7', '8', '9'}) == 0x4b);
}

void routes() {
    Gateway g;
    auto first = g.receive(protect(speed, 15), 0);
    CHECK(first.output && first.output->bus == body && first.output->id == 0x320);
    CHECK(first.output->data == Bytes({4, 0xd3, 1}));
    auto reverse = g.receive(protect(climate, 15), 1);
    CHECK(reverse.output && reverse.output->bus == pt && reverse.output->id == 0x180);
    CHECK(reverse.output->data == Bytes({1, 0xce, 0xff}));
    CHECK(g.receive(protect(speed, 0), 2).output);
    CHECK(g.receive(protect(climate, 0), 3).output);
    CHECK(g.receive(*first.output, 4).decision == Decision::filtered);
    CHECK(g.receive({body, 0x120, {}}, 5).decision == Decision::filtered);
    CHECK(g.receive({pt, 0x120, {}}, 6).decision == Decision::length);
    auto wrong = speed;
    wrong.id++;
    wrong = protect(wrong, 1);
    wrong.id--;
    CHECK(g.receive(wrong, 7).decision == Decision::crc);
    auto invalid = speed;
    invalid.data[4] = 2;
    CHECK(g.receive(protect(invalid, 1), 8).decision == Decision::range);
    CHECK(g.receive(protect(speed, 2), 9).output);
}

void signal_boundaries() {
    Gateway g;
    Frame fast{pt, 0x120, {0x30, 0x75, 0x28, 0x23, 0}};
    auto max_speed = g.receive(protect(fast, 0), 0);
    CHECK(max_speed.output && max_speed.output->data == Bytes({0x0b, 0xb8, 0}));
    ++fast.data[0];
    CHECK(g.receive(protect(fast, 1), 1).decision == Decision::range);
    --fast.data[0];
    ++fast.data[2];
    CHECK(g.receive(protect(fast, 2), 2).decision == Decision::range);

    auto cold = g.receive(protect({body, 0x250, {0, 0}}, 0), 3);
    CHECK(cold.output && cold.output->data == Bytes({0, 0x70, 0xfe}));
    auto hot = g.receive(protect({body, 0x250, {120, 7}}, 1), 4);
    CHECK(hot.output && hot.output->data == Bytes({1, 0x20, 3}));
    CHECK(g.receive(protect({body, 0x250, {121, 7}}, 2), 5).decision == Decision::range);
    CHECK(g.receive(protect({body, 0x250, {120, 8}}, 3), 6).decision == Decision::range);

    Frame reserved{body, 0x250, {35, 3, 0x14, crc8({2, 0x50, 4, 35, 3, 0x14})}};
    CHECK(g.receive(reserved, 7).decision == Decision::format);
    CHECK(g.receive(protect(climate, 4), 8).output);
}

void faults() {
    Gateway g;
    CHECK(g.receive(protect(speed, 2), 0).output);
    for (unsigned bit = 0; bit < 56; ++bit) {
        auto damaged = protect(speed, 3);
        damaged.data[bit / 8] ^= 1u << (bit % 8);
        CHECK(g.receive(damaged, bit + 1).decision == Decision::crc);
    }
    CHECK(g.receive(protect(speed, 3), 60).output);
    CHECK(g.receive(protect(speed, 3), 61).decision == Decision::duplicate);
    CHECK(g.receive(protect(speed, 2), 62).decision == Decision::stale);
    CHECK(g.receive(protect(speed, 11), 63).decision == Decision::stale);
    CHECK(g.receive(protect(speed, 5), 64).decision == Decision::gap);
    CHECK(g.receive(protect(speed, 6), 65).output);
    CHECK(g.receive(protect(speed, 6), 100064).decision == Decision::duplicate);
    CHECK(g.receive(protect(speed, 6), 100065).output);
}
} // namespace

int main() try {
    wire_vectors();
    routes();
    signal_boundaries();
    faults();
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
