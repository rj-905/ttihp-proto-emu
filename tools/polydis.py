#!/usr/bin/env python3
"""polydis.py — Disassembler for Polywire Rev 1.0 (Format I / Format J 16-bit ISA)."""

import argparse

JMP_COND_REV = {0: "ALWAYS", 1: "X--", 2: "Y--", 3: "PIN_H", 4: "PIN_L", 5: "RX_FULL", 6: "TX_EMPTY", 7: "RSV"}
WAIT_REV     = {0: "PIN_H", 1: "PIN_L", 2: "EDGE_RISE", 3: "EDGE_FALL", 4: "TICK"}
IN_REV       = {0: "PIN", 1: "X", 2: "Y", 3: "OSR"}
OUT_REV      = {0: "PINS", 1: "X", 2: "Y", 3: "ISR", 4: "NULL"}
REG_REV      = {0: "X", 1: "Y", 2: "OSR", 3: "ISR"}
MOD_REV      = {0: "COPY", 1: "INV", 2: "BITREV", 3: "RSV"}
SET_REV      = {0: "X", 1: "Y", 2: "SIDE_APPLY", 3: "TIMER_EN"}
XFER_REV     = {0: "PUSH", 1: "PULL", 2: "PUSH_NB", 3: "PULL_NB"}
CTRL_REV     = {0: "NOP", 1: "HALT", 2: "FLAG_ERR", 3: "CLR_TIMER", 4: "IRQ_SET"}


def disasm_word(word):
    op   = (word >> 12) & 0xF
    a    = (word >> 9)  & 0x7
    b    = (word >> 4)  & 0x1F
    side = (word >> 1)  & 0x7
    d    = word & 0x1
    d_sfx = f" [{d}]" if d else ""

    if op == 0:
        tgt = (word >> 1) & 0xFF
        return f"JMP {JMP_COND_REV.get(a, str(a))}, {tgt}{d_sfx}"

    s_sfx = f", SIDE {side}" if side else ""
    if op == 1:
        return f"WAIT {WAIT_REV.get(a, str(a))}, {b}{d_sfx}"
    if op == 2:
        return f"IN {IN_REV.get(a, str(a))}, {b}{s_sfx}{d_sfx}"
    if op == 3:
        return f"OUT {OUT_REV.get(a, str(a))}, {b}{s_sfx}{d_sfx}"
    if op == 4:
        return f"MOV {REG_REV.get(a, str(a))}, {REG_REV.get(b & 7, str(b & 7))}, {MOD_REV.get((b >> 3) & 3)}{s_sfx}{d_sfx}"
    if op == 5:
        return f"SET {SET_REV.get(a, str(a))}, {b}{s_sfx}{d_sfx}"
    if op == 6:
        return f"XFER {XFER_REV.get(a, str(a))}, {b}{s_sfx}{d_sfx}"
    if op == 7:
        return f"CTRL {CTRL_REV.get(a, str(a))}, {b}{s_sfx}{d_sfx}"
    return f"RSV_{op:X} 0x{word:04X}"


def main():
    ap = argparse.ArgumentParser(description="Polywire Rev 1.0 Disassembler")
    ap.add_argument("input", help="Input .hex file (one 16-bit hex word per line)")
    args = ap.parse_args()
    with open(args.input, "r", encoding="utf-8") as f:
        for pc, line in enumerate(f):
            tok = line.strip()
            if not tok:
                continue
            w = int(tok, 16)
            print(f"{pc:03d}: 0x{w:04X}  {disasm_word(w)}")


if __name__ == "__main__":
    main()
