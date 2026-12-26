#!/usr/bin/env python3
"""polyasm.py — Strict assembler for Polywire Rev 1.0 (Format I / Format J 16-bit ISA).

Checks enforced:
  - JMP (Format J) has NO side-pattern field (exact 16-bit: [0000][cond:3][target:8][d:1])
  - WAIT purity (F7): SIDE is disallowed on WAIT instructions
  - Branch target bounds: 0 <= target < IMEM_DEPTH
  - Optional OUT/SIDE overlap check via `.out_mask` / `.side_mask` directives

Usage:
  python tools/polyasm.py program.asm -o program.hex
"""

import argparse
import re
import sys

OPCODES = {
    "JMP":  0x0,
    "WAIT": 0x1,
    "IN":   0x2,
    "OUT":  0x3,
    "MOV":  0x4,
    "SET":  0x5,
    "XFER": 0x6,
    "CTRL": 0x7,
}

JMP_COND = {
    "ALWAYS":   0, "AL":       0,
    "X--":      1, "XDEC":     1,
    "Y--":      2, "YDEC":     2,
    "PIN_H":    3, "PINH":     3,
    "PIN_L":    4, "PINL":     4,
    "RX_FULL":  5,
    "TX_EMPTY": 6,
}

WAIT_MODE = {
    "PIN_H":     0,
    "PIN_L":     1,
    "EDGE_RISE": 2,
    "EDGE_FALL": 3,
    "TICK":      4,
    "TIMER":     4,
}

IN_SRC   = {"PIN": 0, "PINS": 0, "X": 1, "Y": 2, "OSR": 3}
OUT_DST  = {"PIN": 0, "PINS": 0, "X": 1, "Y": 2, "ISR": 3, "NULL": 4}
MOV_DST  = {"X": 0, "Y": 1, "OSR": 2, "ISR": 3}
MOV_SRC  = {"X": 0, "Y": 1, "OSR": 2, "ISR": 3}
MOV_MOD  = {"": 0, "COPY": 0, "INV": 1, "NOT": 1, "BITREV": 2, "REV": 2}
SET_DST  = {"X": 0, "Y": 1, "SIDE": 2, "SIDE_APPLY": 2, "TIMER_EN": 3}
XFER_OP  = {"PUSH": 0, "PULL": 1, "PUSH_NB": 2, "PULL_NB": 3}
CTRL_OP  = {"NOP": 0, "HALT": 1, "FLAG_ERR": 2, "CLR_TIMER": 3, "IRQ_SET": 4}


def fmt_i(op, a=0, b=0, side=0, d=0):
    assert 0 <= op <= 0xF
    assert 0 <= a <= 0x7
    assert 0 <= b <= 0x1F
    assert 0 <= side <= 0x7
    assert d in (0, 1)
    return (op << 12) | (a << 9) | (b << 4) | (side << 1) | d


def fmt_j(cond, target, d=0):
    assert 0 <= cond <= 0x7
    assert 0 <= target <= 0xFF
    assert d in (0, 1)
    return (cond << 9) | (target << 1) | d


def parse_int(tok):
    return int(tok, 0)


def assemble(source, imem_depth=128):
    lines = source.splitlines()
    labels = {}
    parsed = []
    out_mask = None
    side_mask = None

    # Pass 1: strip comments, collect directives & labels
    pc = 0
    for lineno, raw in enumerate(lines, 1):
        code = raw.split(";", 1)[0].split("#", 1)[0].strip()
        if not code:
            continue
        if code.startswith("."):
            parts = code.split()
            if parts[0] == ".out_mask":
                out_mask = parse_int(parts[1])
            elif parts[0] == ".side_mask":
                side_mask = parse_int(parts[1])
            else:
                raise ValueError(f"Line {lineno}: unknown directive '{parts[0]}'")
            continue
        while ":" in code:
            lbl, rest = code.split(":", 1)
            lbl = lbl.strip()
            if lbl in labels:
                raise ValueError(f"Line {lineno}: duplicate label '{lbl}'")
            labels[lbl] = pc
            code = rest.strip()
        if not code:
            continue
        parsed.append((lineno, pc, code))
        pc += 1

    if pc > imem_depth:
        raise ValueError(f"Program length {pc} exceeds IMEM_DEPTH {imem_depth}")

    # Pass 2: encode Format I / Format J instructions
    words = []
    listing = []
    for lineno, pc, code in parsed:
        # Extract optional trailing delay [d]
        d = 0
        m_d = re.search(r"\[\s*([01])\s*\]\s*$", code)
        if m_d:
            d = int(m_d.group(1))
            code = code[:m_d.start()].strip()

        # Extract optional SIDE <n>
        has_side = False
        side_val = 0
        m_side = re.search(r",?\s*\bSIDE\s+(\S+)\s*$", code, re.IGNORECASE)
        if m_side:
            has_side = True
            side_val = parse_int(m_side.group(1))
            if not (0 <= side_val <= 7):
                raise ValueError(f"Line {lineno}: SIDE index {side_val} out of range 0..7")
            code = code[:m_side.start()].strip()

        toks = [t for t in re.split(r"[\s,]+", code) if t]
        mnem = toks[0].upper()
        args = toks[1:]

        if mnem == "NOP":
            mnem = "CTRL"
            args = ["NOP"]

        if mnem not in OPCODES:
            raise ValueError(f"Line {lineno}: unknown mnemonic '{mnem}'")

        if mnem == "JMP":
            if has_side:
                raise ValueError(f"Line {lineno}: JMP (Format J) does NOT support SIDE")
            if len(args) == 1:
                cond_s, tgt_s = "ALWAYS", args[0]
            elif len(args) == 2:
                cond_s, tgt_s = args[0].upper(), args[1]
            else:
                raise ValueError(f"Line {lineno}: JMP expects [cond,] target")
            if cond_s not in JMP_COND:
                raise ValueError(f"Line {lineno}: unknown JMP condition '{cond_s}'")
            tgt = labels[tgt_s] if tgt_s in labels else parse_int(tgt_s)
            if not (0 <= tgt < imem_depth):
                raise ValueError(f"Line {lineno}: JMP target {tgt} out of bounds 0..{imem_depth-1}")
            word = fmt_j(JMP_COND[cond_s], tgt, d)

        elif mnem == "WAIT":
            if has_side:
                raise ValueError(f"Line {lineno}: WAIT purity violation (F7) — SIDE forbidden on WAIT")
            mode_s = args[0].upper()
            if mode_s not in WAIT_MODE:
                raise ValueError(f"Line {lineno}: unknown WAIT mode '{mode_s}'")
            val = parse_int(args[1]) if len(args) > 1 else 1
            if not (0 <= val <= 31):
                raise ValueError(f"Line {lineno}: WAIT arg {val} out of range 0..31")
            word = fmt_i(OPCODES["WAIT"], a=WAIT_MODE[mode_s], b=val, side=0, d=d)

        elif mnem == "IN":
            src_s = args[0].upper()
            if src_s not in IN_SRC:
                raise ValueError(f"Line {lineno}: unknown IN source '{src_s}'")
            arg = parse_int(args[1]) if len(args) > 1 else 1
            word = fmt_i(OPCODES["IN"], a=IN_SRC[src_s], b=arg & 0x1F, side=side_val, d=d)

        elif mnem == "OUT":
            dst_s = args[0].upper()
            if dst_s not in OUT_DST:
                raise ValueError(f"Line {lineno}: unknown OUT dest '{dst_s}'")
            if has_side and dst_s in ("PIN", "PINS") and out_mask is not None and side_mask is not None:
                if out_mask & side_mask:
                    print(
                        f"WARNING Line {lineno}: OUT/SIDE overlap mask=0x{out_mask & side_mask:02x} "
                        f"(RTL enforces OUT > SIDE)",
                        file=sys.stderr,
                    )
            cnt = parse_int(args[1]) if len(args) > 1 else 1
            word = fmt_i(OPCODES["OUT"], a=OUT_DST[dst_s], b=cnt & 0x1F, side=side_val, d=d)

        elif mnem == "MOV":
            dst_s = args[0].upper()
            src_s = args[1].upper()
            mod_s = args[2].upper() if len(args) > 2 else ""
            if dst_s not in MOV_DST or src_s not in MOV_SRC or mod_s not in MOV_MOD:
                raise ValueError(f"Line {lineno}: invalid MOV operands {args}")
            b = (MOV_MOD[mod_s] << 3) | MOV_SRC[src_s]
            word = fmt_i(OPCODES["MOV"], a=MOV_DST[dst_s], b=b, side=side_val, d=d)

        elif mnem == "SET":
            dst_s = args[0].upper()
            if dst_s not in SET_DST:
                raise ValueError(f"Line {lineno}: unknown SET dest '{dst_s}'")
            imm = parse_int(args[1]) if len(args) > 1 else 0
            if not (0 <= imm <= 31):
                raise ValueError(f"Line {lineno}: SET immediate {imm} out of range 0..31")
            word = fmt_i(OPCODES["SET"], a=SET_DST[dst_s], b=imm, side=side_val, d=d)

        elif mnem == "XFER":
            xop_s = args[0].upper()
            if xop_s not in XFER_OP:
                raise ValueError(f"Line {lineno}: unknown XFER op '{xop_s}'")
            flags = parse_int(args[1]) if len(args) > 1 else 1
            word = fmt_i(OPCODES["XFER"], a=XFER_OP[xop_s], b=flags & 0x1F, side=side_val, d=d)

        elif mnem == "CTRL":
            cop_s = args[0].upper()
            if cop_s not in CTRL_OP:
                raise ValueError(f"Line {lineno}: unknown CTRL op '{cop_s}'")
            arg = parse_int(args[1]) if len(args) > 1 else 0
            word = fmt_i(OPCODES["CTRL"], a=CTRL_OP[cop_s], b=arg & 0x1F, side=side_val, d=d)

        words.append(word)
        listing.append(f"{pc:03d}: 0x{word:04X}  ; {raw.strip()}")

    return words, listing


def main():
    ap = argparse.ArgumentParser(description="Polywire Rev 1.0 Assembler")
    ap.add_argument("input", help="Input .asm file")
    ap.add_argument("-o", "--output", help="Output .hex file")
    ap.add_argument("-l", "--list", action="store_true", help="Print PC listing")
    ap.add_argument("--depth", type=int, default=128, help="IMEM depth (default: 128)")
    args = ap.parse_args()

    with open(args.input, "r", encoding="utf-8") as f:
        src = f.read()

    words, listing = assemble(src, imem_depth=args.depth)
    if args.list or not args.output:
        print("\n".join(listing))
    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            for w in words:
                f.write(f"{w:04X}\n")


if __name__ == "__main__":
    main()
