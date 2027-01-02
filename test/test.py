# SPDX-License-Identifier: Apache-2.0
"""Run .cmi programs on chip."""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "assembler"))
from cmi16_assembler import assemble

BIT = 60_000_000 / 115200


async def boot(dut, name, ui_idle):
    """Reset chip, load programs/<name>.cmi over ui[2:0], then boot."""
    path = os.path.join(HERE, "..", "programs", name + ".cmi")
    with open(path) as f:
        words = assemble(f.read(), base_dir=os.path.dirname(path))[0]
    assert len(words) <= 512, f"{name} does not fit"
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    for word in words:
        for i in range(15, -1, -1):
            bit = (word >> i) & 1
            for sck in (0, 1):
                await FallingEdge(dut.clk)
                dut.ui_in.value = 1 | sck << 1 | bit << 2
                await ClockCycles(dut.clk, 3)
    await ClockCycles(dut.clk, 5)
    await FallingEdge(dut.clk)
    dut.ui_in.value = ui_idle


@cocotb.test()
async def test_uart_soft(dut):
    """Echo each line in uppercase. RX = ui[3], TX = uo[4]."""
    await boot(dut, "uart_soft", 0x88)
    bits = [1] * 4
    for ch in b"Hi, cmi16!\r":
        bits += [0] + [(ch >> i) & 1 for i in range(8)] + [1]
    want = b"HI, CMI16!\r\n"

    got, rx_start, shift, n, prev = bytearray(), None, 0, 0, 0
    for cycle in range(int(BIT * (len(bits) + 10 * len(want) + 20))):
        await FallingEdge(dut.clk)
        i = int(cycle / BIT)
        dut.ui_in.value = 0x80 | (bits[i] if i < len(bits) else 1) << 3
        tx = (int(dut.uo_out.value) >> 4) & 1
        if rx_start is None:
            if prev and not tx:
                rx_start, shift, n = cycle, 0, 0
        elif cycle >= rx_start + int(BIT * (n + 1.5)):
            if n < 8:
                shift |= tx << n
                n += 1
            else:
                assert tx, "bad stop bit"
                got.append(shift)
                rx_start = None
        prev = tx
        if len(got) == len(want):
            break
    assert bytes(got) == want, got


@cocotb.test()
async def test_spi_flash(dut):
    """JEDEC ID, then 16 bytes. SCK uo[0], MOSI uo[1], CS_n uo[2], MISO ui[3]."""
    await boot(dut, "spi_flash", 0x80)
    jedec, data = [0xEF, 0x40, 0x18], [(37 * i + 11) & 0xFF for i in range(16)]
    frames, inbits, sck_q, cs_q, miso = [], [], 0, 1, 0
    idle_seen = False
    for _ in range(40000):
        await FallingEdge(dut.clk)
        uo = int(dut.uo_out.value)
        sck, mosi, cs = uo & 1, (uo >> 1) & 1, (uo >> 2) & 1
        idle_seen = idle_seen or cs == 1
        if not idle_seen:
            continue
        if not cs:
            if cs_q:
                inbits = []
            if sck and not sck_q:
                inbits.append(mosi)
            elif not sck:
                # drive the bit master samples on next rising edge
                n = len(inbits)
                cmd = int("".join(map(str, inbits[:8])), 2) if n >= 8 else None
                head = 8 if cmd == 0x9F else 32
                reply = jedec if cmd == 0x9F else data
                miso = 0
                if cmd is not None and head <= n < head + 8 * len(reply):
                    miso = (reply[(n - head) // 8] >> (7 - (n - head) % 8)) & 1
        elif not cs_q:
            frames.append([int("".join(map(str, inbits[i:i + 8])), 2) for i in range(0, len(inbits), 8)])
        dut.ui_in.value = 0x80 | miso << 3
        sck_q, cs_q = sck, cs
        if len(frames) == 2:
            break
    assert len(frames) == 2, frames
    assert frames[0][0] == 0x9F and len(frames[0]) == 4, frames[0]
    assert frames[1][:4] == [0x03, 0, 0, 0] and len(frames[1]) == 20, frames[1]

    if os.environ.get("GATES") != "yes":   # SRAM contents only reachable in RTL
        await ClockCycles(dut.clk, 50)
        mem = dut.user_project.dmem.i_SRAM_1P_behavioral_bm_bist.memory
        assert [int(mem[i].value) & 0xFF for i in range(3)] == jedec
        assert [int(mem[16 + i].value) & 0xFF for i in range(16)] == data