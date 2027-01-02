"""Somfy RTS waveform as an edge list of (level, microseconds).

Timings follow the test vector of issue RFD-FHEM/SIGNALDuino#452 (half bit 640 us),
the frame layout follows the usual Somfy RTS description (wake-up, hardware sync,
software sync, 56 Manchester bits, inter frame gap).
"""

HALF = 640
HW_SYNC = 2560
SW_SYNC = 4850
GAP = 30415  # nominal silence between two frames, after the last half bit

# D= value the issue expects: one leading 0 (from the software sync low) + 56 frame bits
EXAMPLE_HEX = "52DFDFED465C550"


def obfuscate(plain):
    out = [plain[0]]
    for byte in plain[1:]:
        out.append(byte ^ out[-1])
    return out


def deobfuscate(obf):
    return [obf[0]] + [obf[i] ^ obf[i - 1] for i in range(1, 7)]


def build(key, ctrl, code, address):
    """Obfuscated 7 byte frame with valid checksum."""
    plain = [key, ctrl << 4, code >> 8, code & 0xFF, *address.to_bytes(3, "big")]
    cks = 0
    for byte in plain:
        cks ^= byte ^ (byte >> 4)
    plain[1] |= cks & 0xF
    return obfuscate(plain)


def example_frame():
    bits = format(int(EXAMPLE_HEX, 16), "060b")[:57]
    return list(int(bits[1:], 2).to_bytes(7, "big"))


def frame_bits(frame):
    return "".join(format(byte, "08b") for byte in frame)


def expected_hex(frame):
    return format(int("0" + frame_bits(frame) + "000", 2), "015X")


def transmission(frame, *, first, gap):
    edges = []
    if first:
        edges += [("H", 9415), ("L", 89565)]
    edges += [("H", HW_SYNC), ("L", HW_SYNC)] * (2 if first else 7)
    edges += [("H", SW_SYNC), ("L", HALF)]
    for bit in frame_bits(frame):
        edges += [("L", HALF), ("H", HALF)] if bit == "1" else [("H", HALF), ("L", HALF)]
    edges.append(("L", gap))
    return edges


def keypress(frame, repeats=3, gap=GAP, last_gap=200000):
    """One button press: first frame plus repeats, silence after the last one."""
    edges = []
    for i in range(repeats + 1):
        edges += transmission(frame, first=i == 0, gap=last_gap if i == repeats else gap)
    return edges
