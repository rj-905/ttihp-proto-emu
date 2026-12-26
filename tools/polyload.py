#!/usr/bin/env python3
"""polyload.py — Host SPI frame encoder (CRC-16-CCITT + whole-image wr_cnt) for Polywire Rev 1.0."""

SYNC_BYTE       = 0xA5
OP_NOP          = 0x0
OP_WRITE_IMEM   = 0x1
OP_WRITE_SIDE   = 0x2
OP_WRITE_CONFIG = 0x3
OP_READ_STATUS  = 0x4
OP_COMMIT       = 0x5
OP_START        = 0x6
OP_STOP         = 0x7
OP_PUSH_TX      = 0x8
OP_PULL_RX      = 0x9


def crc16_ccitt(body_bytes: bytes) -> int:
    c = 0xFFFF
    for byte in body_bytes:
        for bit in range(7, -1, -1):
            fb = ((c >> 15) & 1) ^ ((byte >> bit) & 1)
            c = ((c << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return c


def build_frame(eng: int, op: int, addr: int, payload: int, sync: int = SYNC_BYTE, crc_xor: int = 0) -> bytes:
    assert 0 <= eng <= 3
    assert 0 <= op <= 0xF
    assert 0 <= addr <= 0xFF
    assert 0 <= payload <= 0xFFFF
    hdr = ((eng & 0x3) << 6) | (op & 0xF)
    body = bytes([sync & 0xFF, hdr, addr & 0xFF, (payload >> 8) & 0xFF, payload & 0xFF])
    crc = crc16_ccitt(body) ^ crc_xor
    return body + bytes([(crc >> 8) & 0xFF, crc & 0xFF])


def build_image_frames(eng: int, imem_words, side_table=None, config_regs=None, auto_start=True):
    """Build complete CRC-16 + wr_cnt-checked loader frame sequence."""
    frames = []
    wr_cnt = 0
    for addr, word in enumerate(imem_words):
        frames.append(build_frame(eng, OP_WRITE_IMEM, addr, word))
        wr_cnt += 1
    for addr, word in enumerate(side_table or []):
        frames.append(build_frame(eng, OP_WRITE_SIDE, addr, word))
        wr_cnt += 1
    for addr, word in (config_regs or {}).items():
        frames.append(build_frame(eng, OP_WRITE_CONFIG, addr, word))
        wr_cnt += 1
    frames.append(build_frame(eng, OP_COMMIT, 0, wr_cnt))
    if auto_start:
        frames.append(build_frame(eng, OP_START, 0, 0))
    return frames, wr_cnt
