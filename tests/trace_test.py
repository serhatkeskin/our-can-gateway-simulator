"""Reconcile CLI output with an independent bit-string model and interval accounting."""

import csv
import math
import subprocess
import sys
import tempfile
import unittest
from collections import Counter, defaultdict
from pathlib import Path

EXE = Path(sys.argv.pop(1)).resolve()
SCENARIOS = Path(__file__).resolve().parents[1] / "scenarios"
BIT_US = {"powertrain": 2, "body": 4}


def remainder(message, polynomial):
    while message.bit_length() >= polynomial.bit_length():
        message ^= polynomial << (message.bit_length() - polynomial.bit_length())
    return message


def occupied_bits(identifier, data):
    prefix = f"0{identifier:011b}000{len(data):04b}" + "".join(f"{b:08b}" for b in data)
    crc = remainder(int(prefix, 2) << 15, 0xC599)
    stuffed = ""
    for bit in prefix + f"{crc:015b}":
        stuffed += bit
        if stuffed.endswith(bit * 5):
            stuffed += "1" if bit == "0" else "0"
    return len(stuffed) + 13


def envelope(identifier, data, counter):
    payload = data + bytes([counter])
    stream = identifier.to_bytes(2, "big") + bytes([len(payload) + 1]) + payload
    register = (0xFF << (8 * len(stream))) ^ (int.from_bytes(stream, "big") << 8)
    return payload + bytes([remainder(register, 0x11D) ^ 0xFF])


class TraceTest(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.trace = Path(work.name) / "trace.csv"

    def replay(self, name):
        path = SCENARIOS / (name + ".can")
        result = subprocess.run(
            [EXE, path, self.trace], capture_output=True, text=True, check=True
        )
        with self.trace.open() as file:
            rows = list(csv.DictReader(file))
        lines = result.stdout.splitlines()
        window = int(lines[0].split()[1])
        self.assertEqual(len(rows), int(lines[0].split()[4]))
        counts = Counter(r["status"] for r in rows)
        self.assertEqual(set(lines[1].split()), {f"{k}={v}" for k, v in counts.items()})

        occupied = defaultdict(list)
        arrivals = defaultdict(list)
        delays = defaultdict(list)
        for row in rows:
            self.assertNotIn(None, row)
            self.assertNotIn(None, row.values())
            release = int(row["release_us"])
            self.assertLessEqual(release, int(row["src_sof_us"]))
            for side in ("src_", "dst_"):
                if side == "dst_" and row["status"] != "delivered":
                    self.assertFalse(
                        any(v for k, v in row.items() if k.startswith("dst_"))
                    )
                    self.assertFalse(row["latency_us"] or row["wait_us"])
                    continue
                bus = row[side + "bus"]
                data = bytes.fromhex(row[side + "data"])
                bits = occupied_bits(int(row[side + "id"], 16), data)
                self.assertEqual(bits, int(row[side + "bits"]))
                start, end = int(row[side + "sof_us"]), int(row[side + "eof_us"])
                self.assertEqual(end - start, BIT_US[bus] * (bits - 3))
                occupied[bus].append((start, end + 3 * BIT_US[bus]))
                if side == "src_":
                    arrivals[bus].append((release, bits * BIT_US[bus]))
                    continue

                source = row["src_bus"]
                self.assertNotEqual(source, bus)
                if bus == "body":
                    target, signals = 0x320, bytes.fromhex("04D301")
                else:
                    temp = (int(row["src_data"][:2], 16) - 40) * 10
                    target, signals = (
                        0x180,
                        b"\x01" + temp.to_bytes(2, "little", signed=True),
                    )
                self.assertEqual(int(row["dst_id"], 16), target)
                self.assertEqual(
                    data, envelope(target, signals, len(delays[source]) % 16)
                )
                latency = end - int(row["src_eof_us"])
                delays[source].append(latency)
                self.assertEqual(latency, int(row["latency_us"]))
                self.assertEqual(latency, 80 + int(row["wait_us"]) + end - start)
                self.assertTrue(0 <= int(row["wait_us"]) < 4920)

        for bus in BIT_US:
            intervals = sorted(occupied[bus])
            for prev, cur in zip(intervals, intervals[1:]):
                self.assertLessEqual(prev[1], cur[0])
            on = sum(max(0, min(b, window) - a) for a, b in intervals)
            # Work-conserving bus. Total busy time is independent of arbitration order.
            off = idle = 0
            for at, duration in sorted(arrivals[bus]):
                start = max(idle, at)
                idle = start + duration
                off += max(0, min(idle, window) - start)
            load, stats = [line.split() for line in lines if line.startswith(bus)]
            for got, expected in zip(load[1:], [off, on, on - off]):
                self.assertAlmostEqual(
                    float(got), expected * 100 / window, delta=0.000501
                )
            samples = sorted(delays[bus])
            expected = [len(samples)]
            if samples:
                expected += [
                    samples[0],
                    samples[math.ceil(len(samples) * 0.5) - 1],
                    samples[math.ceil(len(samples) * 0.95) - 1],
                    samples[-1],
                ]
            self.assertEqual(list(map(int, stats[3:])), expected)
        return counts

    def test_commute(self):
        self.assertEqual(self.replay("commute"), {"delivered": 150, "filtered": 1400})

    def test_faults(self):
        self.assertEqual(
            self.replay("faults"),
            dict(
                delivered=10,
                crc=1,
                stale=1,
                duplicate=1,
                gap=1,
                length=1,
                range=1,
                filtered=1,
            ),
        )

    def test_burst(self):
        self.assertEqual(
            self.replay("burst"), dict(delivered=29, filtered=14, overflow=7, expired=4)
        )

    def test_reject_invalid_traffic(self):
        path = self.trace.with_suffix(".can")
        for line in (
            "0,0,body,320,raw,-",
            "0,0,powertrain,180,raw,-",
            "0,0,body,800,raw,-",
            "0,0,body,120,e2e:16,11",
            "5,0,body,111,raw,0",
            "0,0,body,123,raw,-0",
            "0,1,body,123,raw,001122334455667788",
            "0,0,cabin,123,raw,AB",
            "10,0,body,123,raw,AB",
            "-1,0,body,123,raw,AB",
            "0,0,body,123,unknown,12",
        ):
            with self.subTest(line=line):
                path.write_text("window_us=10\n" + line + "\n")
                result = subprocess.run([EXE, path, self.trace], capture_output=True)
                self.assertEqual(result.returncode, 1)
                self.assertFalse(self.trace.exists())


if __name__ == "__main__":
    unittest.main()
