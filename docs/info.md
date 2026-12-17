<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Polywire is a programmable protocol emulator ASIC targeting Tiny Tapeout IHP 130nm (`sg13cmos5l`, `8x4` tiles) for the Jane Street Protocol Emulator ASIC Competition.

Currently running initial baseline synthesis and area calibration (`tt_um_rj905_polywire`).

## How to test

Run the cocotb testbench in `test/` using `make`.

## External hardware

None required for baseline simulation; Tiny Tapeout demo board for silicon bring-up.
