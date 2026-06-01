# CAN gateway simulator

A C++17 discrete-event model of a gateway between a 500 kbit/s powertrain bus and a 250 kbit/s body bus. It routes speed and climate signals in opposite directions, checks message integrity, and measures how much time each frame spends waiting to cross the gateway.

**A 7.112 ms burst on the body bus is enough to lose 11 speed updates.** In [the burst scenario](scenarios/burst.can), 14 high-priority frames are ready at time zero. Speed samples arrive every 500 µs. Four queued samples expire and seven hit a full queue. Once the bus clears, the first successful crossing takes 1,758 µs from receipt to delivery.

![First 12 ms of the burst trace with expired, dropped and forwarded samples](docs/burst.svg)

The first delivered sample finishes ingress at 5,710 µs. Processing takes 80 µs, arbitration adds 1,322 µs, and transmission takes 356 µs. A latency percentile alone would hide the 11 lost updates.

## Run

Use CMake 3.20+, a C++17 compiler and Python 3.8+ for tests. The simulator has no runtime dependencies beyond the C++ standard library. Use `-DBUILD_TESTING=OFF` for a build without Python.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure

build/can-gateway scenarios/commute.can build/commute.csv
build/can-gateway scenarios/faults.can build/faults.csv
build/can-gateway scenarios/burst.can build/burst.csv
python3 docs/burst.py < build/burst.csv > build/burst.svg
```

Omit the second argument for a summary only. The optional CSV file is overwritten. Each row links a source transmission to its disposition and, if delivered, the destination transmission. Rows follow source start time. All times use simulated microseconds.

## What routing costs

[Commute](scenarios/commute.can) replays the same 1,550 releases twice over one second. The baseline disables forwarding. With routing enabled, 1,400 background frames are filtered and all 150 routed frames reach their destinations.

| Bus | Baseline load | Routing enabled | Change in percentage points |
| --- | ---: | ---: | ---: |
| Powertrain | 18.499% | 19.430% | +0.931 |
| Body | 34.259% | 37.902% | +3.644 |

| Direction | Delivered | Median | p95 | Max |
| --- | ---: | ---: | ---: | ---: |
| Powertrain → body | 100 | 706 µs | 852 µs | 852 µs |
| Body → powertrain | 50 | 260 µs | 264 µs | 264 µs |

The speed route runs twice as often and transmits on the slower bus. It consumes almost four times the additional bus time of the climate route. Deltas use unrounded durations.

- **Load** sums occupied intervals including three intermission bits, clipped to the observation window. The simulator then drains all pending work. Late completions remain in the trace and latency statistics.
- **Gateway latency** runs from source end of frame (EOF) to destination EOF. It includes processing, destination wait and serialization. Source arbitration delay is available separately as `src_sof_us - release_us`. Percentiles use nearest rank over delivered samples.
- **Contention** follows lowest standard ID at each idle boundary. Frames already transmitting run to completion. Equal-ID releases represent one FIFO producer. Each bus has its own clock for availability.
- **Backpressure** uses four pending slots per destination including processing. Overflow drops the newest sample. A queued sample must start transmission before its age reaches 5 ms. At a shared timestamp, expiration precedes reception, releases and arbitration in that order.

## Signal contract

These synthetic IDs and payloads use Classical CAN data frames. The gateway matches both bus and ID. All other traffic stays local. External producers cannot use the destination IDs on their respective buses.

| Source | Application bytes before protection | Destination | Repacked application bytes |
| --- | --- | --- | --- |
| powertrain `120` | Speed in 0.01 km/h (u16 LE), RPM (u16 LE), running (0 or 1) | body `320` | Speed rounded half up to 0.1 km/h (u16 BE), running |
| body `250` | Temperature in °C + 40 (u8), fan level (0–7) | powertrain `180` | Fan active (0 or 1), temperature in 0.1 °C (i16 LE) |

Speed is limited to 300 km/h, engine speed to 9,000 RPM and temperature to −40…80 °C. For example, `120#3930C409010F7C` carries 123.45 km/h at 2,500 RPM with counter 15. Its first forwarded frame is `320#04D301002C`, carrying 123.5 km/h with counter zero.

### E2E and fault handling

Every routed payload ends with a counter byte (0–15, upper nibble zero) followed by [CRC-8/SAE-J1850](https://reveng.sourceforge.io/crc-catalogue/1-15.htm#crc.cat.crc-8-sae-j1850). CRC input is the two-byte big-endian CAN ID, final DLC, application bytes and counter. Each destination has an independent counter that advances only at transmission. The gateway terminates protection on ingress and generates a new envelope after repacking.

[Faults](scenarios/faults.can) exercises wrap, a damaged CRC, loss, duplicate, stale replay, out-of-range data, bad length and a valid ID on the wrong bus. The reverse route continues throughout.

| Ingress check | Action |
| --- | --- |
| Wrong length, CRC or reserved bits | Reject and keep sequence state |
| First valid envelope or ≥100 ms since last sequence update | Establish new baseline |
| Modulo-16 step of 1 | Advance, including 15 → 0 |
| Step of 0 or 8–15 | Reject duplicate or stale sample and keep baseline |
| Step of 2–7 | Reject gap and rebase so the next in-order sample can pass |
| Valid sequence with invalid signals | Consume counter, suppress output |

The four-bit sequence cannot disambiguate long gaps and replay. This project-specific integrity scheme provides no authentication or AUTOSAR conformance claim.

## Write a scenario

```text
window_us=30000
# start_us,period_us,bus,id,mode,payload
0,10000,powertrain,120,e2e:15,3930C40901
0,0,body,250,corrupt:3,2303
500,0,body,010,raw,0000000000000000
```

Use six comma-separated fields without spaces. IDs and bytes are hexadecimal without prefixes. Times and counters are decimal. A zero period releases once. Positive periods repeat up to the exclusive window end. Each row owns its initial counter and increments modulo 16. Use separate one-shot rows to inject duplicates or jumps.

- `raw` sends exact bytes, up to eight, with `-` for zero length.
- `e2e:N` adds protection to up to six application bytes.
- `corrupt:N` flips one E2E CRC bit before the CAN controller computes its link CRC.

The parser accepts up to one hour and one million releases per run. It expands the schedule in memory and preserves file order for simultaneous releases.

## Evidence and scope

[Wire encoder](src/can.cpp) computes CRC-15 over the unstuffed prefix and counts inserted bits from SOF through the CRC sequence per the [Bosch CAN specification](https://www.staffannilsson.eu/developer/can2spec.pdf). [Scheduler](src/simulation.cpp) models successful ACK, fixed 80 µs processing with no CPU contention, and unlimited external producer queues. The model excludes physical faults, error frames, retransmission, extended IDs, CAN FD and hardware timing jitter. Results describe synthetic traffic.

[Protocol tests](tests/test.cpp) flip every bit of a protected speed message and cover range and sequence boundaries. [Scheduler tests](tests/simulation.cpp) exercise simultaneous arbitration, non-preemption, saturation, expiry and recovery. [Trace tests](tests/trace_test.py) use polynomial long division and bit strings to independently check wire lengths and forwarded CRCs, reconstruct both load figures, and verify latency statistics and rejection counts.
