"""Render the first 12 ms of the burst scenario. Read its CSV trace on stdin."""

import csv
import sys

colors = dict(
    expired="#ffad69", overflow="#ee788c", delivered="#5bdebb", filtered="#8ca7da"
)
rows = list(csv.DictReader(sys.stdin))
print(
    '<svg xmlns="http://www.w3.org/2000/svg" width="1040" height="340" viewBox="0 0 1040 340">'
)
print("<title>Speed samples and body bus contention in the burst scenario</title>")
print('<rect width="1040" height="340" fill="#101d30" rx="14"/>')
print('<g font-family="Helvetica,Arial,sans-serif" fill="#f3f6fd">')


def label(x, y, text, size=16, color="#e1e9fa"):
    print(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}">{text}</text>')


def xpos(us):
    return 156 + int(us) * 0.07


label(32, 42, "Body bus contention", 25)
label(
    32,
    70,
    "Each block spans SOF to EOF. Lines connect receipt of a speed sample to its transmission.",
    16,
    "#bdcbde",
)
for tick in range(13):
    x = xpos(tick * 1000)
    print(f'<path d="M{x} 106 V240" stroke="#304058"/>')
    label(x - 5, 264, tick, 15, "#bdcbde")
label(32, 138, "Powertrain")
label(32, 159, "0x120", 14, "#a6bad7")
label(32, 214, "Body")
label(32, 235, "0x010 / 0x320", 14, "#a6bad7")
label(32, 264, "Time (ms)", 15, "#bdcbde")
for row in rows:
    color = colors[row["status"]]
    for side in ("src_", "dst_"):
        start, end = row[side + "sof_us"], row[side + "eof_us"]
        if not start or int(start) >= 12000:
            continue
        x, right = xpos(start), xpos(min(12000, int(end)))
        y = 116 if row[side + "bus"] == "powertrain" else 196
        print(
            f'<rect x="{x:.2f}" y="{y}" width="{right - x:.2f}" height="28" rx="2" fill="{color}"/>'
        )
        if side == "dst_":
            rx = xpos(row["src_eof_us"])
            print(
                f'<path d="M{rx:.2f} 144 L{x:.2f} 196" stroke="{color}" stroke-width="1.5"/>'
            )
for x, key, text in [
    (32, "expired", "Expired"),
    (214, "overflow", "Queue full"),
    (420, "delivered", "Forwarded speed"),
    (705, "filtered", "Higher priority traffic"),
]:
    print(f'<rect x="{x}" y="298" width="14" height="14" rx="2" fill="{colors[key]}"/>')
    label(x + 24, 311, text)
print("</g></svg>")
