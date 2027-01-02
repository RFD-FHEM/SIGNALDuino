#!/usr/bin/env python3
"""Feeds Somfy RTS signals into the simulated firmware and checks the MC messages.

Every MC message must be the complete frame (L=57 and the exact D=). Exit code 1
as long as the firmware drops the last bit.
"""
import re
import subprocess
import sys

import somfy

SIM, ELF = sys.argv[1], sys.argv[2]
MSG = re.compile(r"MC;[^\x03\n]*?D=([0-9A-F]+);C=\d+;L=(\d+);")


def run(edges):
    text = "".join(f"{level} {us}\n" for level, us in edges)
    out = subprocess.run([SIM, ELF], input=text.encode(), capture_output=True, check=True, timeout=120).stdout
    return [(d, int(length)) for d, length in MSG.findall(out.decode("latin-1"))]


def find(tail):
    """Valid frame whose last two bits are `tail` (rolling code search)."""
    for code in range(0x0100, 0x0400):
        frame = somfy.build(0xA7, 0x2, code, 0x123456)
        if somfy.frame_bits(frame).endswith(tail):
            return frame
    raise SystemExit(f"no frame ending in {tail}")


failed = 0


def check(title, edges, frame, frames_sent):
    global failed
    got = run(edges)
    want = (somfy.expected_hex(frame), 57)
    full = sum(m == want for m in got)
    ok = full == frames_sent == len(got)
    failed += not ok
    lengths = ",".join(f"L={length}" for _, length in got) or "keine MC-Meldung"
    print(f"{'OK  ' if ok else 'FAIL'} {title:<62} {full}/{frames_sent} vollstaendig  [{lengths}]")


example = somfy.example_frame()
assert somfy.expected_hex(example) == somfy.EXAMPLE_HEX
plain = somfy.deobfuscate(example)
cks = 0
for byte in plain:
    cks ^= byte ^ (byte >> 4)
assert cks & 0xF == 0, "checksum of the example frame"

print("--- Beispiel aus dem Issue (letztes Bit 0), ein Frame, danach Ruhe")
check("D=52DFDFED465C550", somfy.transmission(example, first=True, gap=200000), example, 1)

print("--- Alle Endungen, ein Frame, danach Ruhe (Pause kommt vom Timer cronjob)")
for tail in ("00", "10", "01", "11"):
    frame = find(tail)
    check(f"letzte zwei Bits {tail}", somfy.transmission(frame, first=True, gap=200000), frame, 1)

print("--- Ganzer Tastendruck: Wake-up + Frame + 3 Wiederholungen")
for gap in (somfy.GAP, 33000):
    for tail in ("00", "10", "01"):
        frame = find(tail)
        check(f"letzte zwei Bits {tail}, Gap {gap} us", somfy.keypress(frame, gap=gap), frame, 4)

print("--- Grenze: Low am Frame-Ende (letztes Halbbit + Gap), danach naechster Frame")
frame = find("10")
for low in (31000, 31900, 31980, 32000, 32007, 32010, 32100, 33000):
    # frame under test first, a second frame ends the pause with an edge
    edges = somfy.transmission(frame, first=True, gap=low - somfy.HALF)
    second = find("01")
    edges += somfy.transmission(second, first=False, gap=200000)
    got = run(edges)
    first = got[0] if got else None
    ok = first == (somfy.expected_hex(frame), 57)
    failed += not ok
    print(f"{'OK  ' if ok else 'FAIL'} Low {low:>6} us -> erster Frame: {'keine Meldung' if not first else f'L={first[1]}'}")

print(f"\n{failed} Fall/Faelle mit unvollstaendiger Nachricht")
sys.exit(1 if failed else 0)
