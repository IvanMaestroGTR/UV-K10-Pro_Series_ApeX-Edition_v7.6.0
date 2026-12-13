#!/usr/bin/env python3
# APRS Log read-only assets: APRS RX's screen texts, Mic-E table, status-bar
# marks and 20x20 symbols (its correlator tables are not needed: no decoder).
#
# The UI texts come first, each padded to a multiple of 4 bytes: draw() reads
# them in one asset_read into a word-aligned stack block.
#
#   ./gen_assets.py aprslog_assets.bin aprslog_assets.h
import os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from app_assets import Assets
from aprs_symbols_20 import BITMAPS, BYTES_PER_ICON, CODES, WIDTH

TITLE = "APRS LOG"                          # the version is in the .app header
EMPTY_CAPS = "EMPTY"                        # status-bar capsule with an empty log

UI = [
    ("T_TITLE",  TITLE),
    ("T_EMPTY",  EMPTY_CAPS),
    ("T_RX",     "RX"),
    ("T_TX",     "TX"),
    ("T_KMH",    "km/h "),
    ("T_CUSTOM", "Custom-"),
]

MIC_MSG = ["Emergency", "Priority", "Special", "Committed",
           "Returning", "In Service", "En Route", "Off Duty"]

def mic_code(c):
    """Digit in bits 0-3 (15 without one: K, L, Z or junk, shown '?' and no
    GeoNav target), message/position bit in bit 4, custom flag in bit 5."""
    digit = 15
    for base in (ord('0'), ord('A'), ord('P')):
        if base <= c < base + 10:
            digit = c - base
    custom = ord('A') <= c <= ord('K')
    bit = c >= ord('P') or custom
    return digit | (int(bit) << 4) | (int(custom) << 5)

a = Assets("APRSLOG")
ui_size = 0
for name, s in UI:
    pad = -(len(s) + 1) % 4                 # keep every offset word-aligned
    a.text(name, s + "\0" * pad)
    ui_size += len(s) + 1 + pad
a.u8("T_MIC", [mic_code(c) for c in range(128)])
a.const("T_TITLE_CHARS", len(TITLE))
a.const("T_EMPTY_CHARS", len(EMPTY_CAPS))
a.table("T_MSG", MIC_MSG)                    # Mic-E standard messages
ui_size += len(MIC_MSG) * (max(map(len, MIC_MSG)) + 1) + 128
a.const("UI_SIZE", ui_size)

# status-bar marks at x = 72-76 as in APRS RX: up (a newer record or rows above),
# down (an older record or rows below)
UP, DN = [0x04, 0x06, 0x07, 0x06, 0x04], [0x10, 0x30, 0x70, 0x30, 0x10]
tail = []
for i in range(4):
    tail += [(u if i & 1 else 0) | (d if i & 2 else 0) for u, d in zip(UP, DN)]
a.u8("BMP_TAIL", tail)
a.const("TAIL_W", len(tail) // 4)

symbol_map = bytearray(128 * 3)
for index, code in enumerate(CODES):
    slot = (ord(code[0]) + 59 * ord(code[1])) & 127
    if symbol_map[slot * 3]:
        raise ValueError("APRS symbol hash collision")
    symbol_map[slot * 3:slot * 3 + 3] = bytes((index + 1, ord(code[0]), ord(code[1])))
a.raw("SYM_MAP", symbol_map)
a.raw("SYM_BITMAPS", BITMAPS)
a.const("SYM_COUNT", len(CODES))
a.const("SYM_W", WIDTH)
a.const("SYM_BYTES", BYTES_PER_ICON)

if __name__ == "__main__":
    a.main()
