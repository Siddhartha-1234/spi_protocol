# SPDX-FileCopyrightText: © 2026 Siddhartha
# SPDX-License-Identifier: Apache-2.0
"""Tests for the SPI master/slave.

Python plays the other side of the wire: an SPI slave when the chip is master,
and an SPI master when the chip is slave.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

MODES = [(0, 0), (0, 1), (1, 0), (1, 1)]          # (CPOL, CPHA) = modes 0..3

CS, MOSI, MISO, SCK, PUSH, POP, CFG, SEL = range(8)
BUSY, RX_AVAIL, RX_FULL, TX_PENDING, TX_FULL, OVERFLOW, IS_MASTER = range(7)


class Chip:
    """Drives the chip's inputs. All changes happen on falling clock edges."""

    def __init__(self, dut):
        self.dut = dut
        self.uio = 1 << CS

    def set(self, bit, value):
        self.uio = (self.uio & ~(1 << bit)) | (value << bit)
        self.dut.uio_in.value = self.uio

    async def cycles(self, n):
        await ClockCycles(self.dut.clk, n)
        await FallingEdge(self.dut.clk)

    async def reset(self):
        cocotb.start_soon(Clock(self.dut.clk, 20, unit="ns").start())
        self.dut.ena.value = 1
        self.dut.ui_in.value = 0
        self.dut.uio_in.value = self.uio
        self.dut.rst_n.value = 0
        await self.cycles(5)
        self.dut.rst_n.value = 1
        await self.cycles(5)

    async def strobe(self, bit):
        self.set(bit, 1)
        await self.cycles(4)
        self.set(bit, 0)
        await self.cycles(4)

    async def config(self, master, cpol, cpha, speed=0):
        self.set(SCK, cpol)                       # idle level of an outside master
        await self.cycles(4)
        self.dut.ui_in.value = master | (cpol << 1) | (cpha << 2) | (speed << 4)
        await self.cycles(2)
        await self.strobe(CFG)

    async def push(self, byte):
        self.dut.ui_in.value = byte
        await self.cycles(2)
        await self.strobe(PUSH)

    async def status(self):
        self.set(SEL, 1)
        await self.cycles(4)
        value = int(self.dut.uo_out.value)
        self.set(SEL, 0)
        await self.cycles(4)
        return value

    async def flag(self, bit):
        return (await self.status() >> bit) & 1

    async def read_all(self, limit=40):
        """Pop every byte out of the receive FIFO."""
        got = []
        while await self.flag(RX_AVAIL):
            got.append(int(self.dut.uo_out.value))
            await self.strobe(POP)
            assert len(got) <= limit, "receive FIFO never empties"
        return got

    def pin(self, bit):
        """Level the chip is driving on a bidirectional pin."""
        assert (int(self.dut.uio_oe.value) >> bit) & 1, f"uio[{bit}] is not driven"
        return int(self.dut.uio_out.value[bit])


class SlaveModel:
    """An SPI slave written in Python, watching the chip's master outputs."""

    def __init__(self, chip, cpol, cpha, replies):
        self.chip, self.cpol, self.cpha = chip, cpol, cpha
        self.replies = list(replies)
        self.received, self.frames = [], 0

    async def run(self):
        chip = self.chip
        prev_sck, prev_cs = self.cpol, 1
        out = shift_in = bits = 0
        fresh = True
        while True:
            await FallingEdge(chip.dut.clk)
            cs, sck = chip.pin(CS), chip.pin(SCK)
            if cs == 1:
                assert sck == self.cpol, "SCK is not at its idle level while CS is high"
                fresh, bits = True, 0
            else:
                if prev_cs == 1:
                    self.frames += 1
                    out = self.replies.pop(0) if self.replies else 0
                    if not self.cpha:
                        chip.set(MISO, out >> 7)
                if sck != prev_sck:
                    leading = sck != self.cpol
                    if leading != bool(self.cpha):          # sampling edge
                        shift_in = ((shift_in << 1) | chip.pin(MOSI)) & 0xFF
                        bits += 1
                        fresh = False
                        if bits == 8:
                            self.received.append(shift_in)
                            bits = 0
                            out = self.replies.pop(0) if self.replies else 0
                    else:                                   # data changes
                        if bits == 0:
                            chip.set(MISO, out >> 7)
                        else:
                            chip.set(MISO, (out >> (7 - bits)) & 1)
            prev_sck, prev_cs = sck, cs


async def master_model(chip, cpol, cpha, data, half=4, select=True):
    """An SPI master written in Python. Returns the bytes read from MISO."""
    read = []
    chip.set(SCK, cpol)
    if select:
        if data and not cpha:
            chip.set(MOSI, data[0] >> 7)
        chip.set(CS, 0)
        await chip.cycles(max(half, 6))
    for byte in data:
        value = 0
        for i in range(8):
            bit = (byte >> (7 - i)) & 1
            if not cpha:
                chip.set(MOSI, bit)
                await chip.cycles(half)
                value = (value << 1) | chip.pin(MISO)       # sample on leading
                chip.set(SCK, 1 - cpol)
                await chip.cycles(half)
                chip.set(SCK, cpol)
            else:
                chip.set(SCK, 1 - cpol)                     # leading: change
                chip.set(MOSI, bit)
                await chip.cycles(half)
                value = (value << 1) | chip.pin(MISO)       # sample on trailing
                chip.set(SCK, cpol)
                await chip.cycles(half)
        read.append(value)
    await chip.cycles(max(half, 6))
    if select:
        chip.set(CS, 1)
        await chip.cycles(8)
    return read


async def wait_master_done(chip, limit=4000):
    for _ in range(limit):
        if not await chip.flag(BUSY) and not await chip.flag(TX_PENDING):
            return
    raise AssertionError("master never finished")


@cocotb.test()
async def test_reset_state(dut):
    """After reset the chip is a slave and drives none of the bus pins."""
    chip = Chip(dut)
    await chip.reset()
    assert int(dut.uio_oe.value) == 0
    assert await chip.status() == 0
    assert int(dut.uo_out.value) == 0


@cocotb.test()
async def test_master_all_modes(dut):
    """Master: a 4-byte burst in each mode, CS low for the whole burst."""
    rng = random.Random(1)
    chip = Chip(dut)
    await chip.reset()
    for cpol, cpha in MODES:
        sent = [rng.randrange(256) for _ in range(4)]
        replies = [rng.randrange(256) for _ in range(4)]
        await chip.config(1, cpol, cpha, speed=1)
        assert int(dut.uio_oe.value) == 0b1011, "master must drive CS, MOSI, SCK only"
        model = SlaveModel(chip, cpol, cpha, replies)
        task = cocotb.start_soon(model.run())
        # queue the bytes while the first one is already on the wire
        for byte in sent:
            await chip.push(byte)
        await wait_master_done(chip)
        task.cancel()
        assert model.received == sent, f"mode {cpol*2+cpha}: slave got {model.received}"
        assert model.frames == 1, f"mode {cpol*2+cpha}: CS should stay low for the burst"
        assert await chip.read_all() == replies, f"mode {cpol*2+cpha}: wrong MISO data"


@cocotb.test()
async def test_master_speeds(dut):
    """SCK half period is 8, 16, 32 or 64 clocks."""
    chip = Chip(dut)
    await chip.reset()
    for speed in range(4):
        await chip.config(1, 0, 0, speed=speed)
        chip.dut.ui_in.value = 0xA5
        await chip.cycles(2)
        chip.set(PUSH, 1)
        edges, prev, n = [], 0, 0
        while len(edges) < 4:
            await FallingEdge(dut.clk)
            n += 1
            sck = chip.pin(SCK)
            if sck != prev:
                edges.append(n)
                prev = sck
            assert n < 2000
        chip.set(PUSH, 0)
        assert {b - a for a, b in zip(edges, edges[1:])} == {8 << speed}
        await wait_master_done(chip)
        await chip.read_all()


@cocotb.test()
async def test_slave_all_modes(dut):
    """Slave: each mode at SCK = clk/8 (6.25 MHz), the fastest supported."""
    rng = random.Random(2)
    chip = Chip(dut)
    await chip.reset()
    for cpol, cpha in MODES:
        sent = [rng.randrange(256) for _ in range(4)]
        replies = [rng.randrange(256) for _ in range(4)]
        await chip.config(0, cpol, cpha)
        for byte in replies:
            await chip.push(byte)
        assert int(dut.uio_oe.value) == 0, "an unselected slave must drive nothing"
        task = cocotb.start_soon(master_model(chip, cpol, cpha, sent, half=4))
        await chip.cycles(20)
        assert int(dut.uio_oe.value) == 0b0100, "a selected slave drives MISO only"
        got = await task
        assert got == replies, f"mode {cpol*2+cpha}: master read {got}, expected {replies}"
        assert await chip.read_all() == sent, f"mode {cpol*2+cpha}: wrong MOSI data"


@cocotb.test()
async def test_slave_does_not_lose_queued_bytes(dut):
    """One byte per CS: each queued reply must go out once, none skipped."""
    chip = Chip(dut)
    await chip.reset()
    for cpol, cpha in MODES:
        await chip.config(0, cpol, cpha)
        for byte in (0x11, 0x22, 0x33):
            await chip.push(byte)
        got = []
        for _ in range(3):
            got += await master_model(chip, cpol, cpha, [0x5A], half=6)
        assert got == [0x11, 0x22, 0x33], f"mode {cpol*2+cpha}: {got}"
        assert await chip.flag(TX_PENDING) == 0
        assert await master_model(chip, cpol, cpha, [0x00]) == [0x00], "empty queue sends 0"
        await chip.read_all()


@cocotb.test()
async def test_slave_partial_byte_is_dropped(dut):
    """CS going high in the middle of a byte discards the half byte."""
    chip = Chip(dut)
    await chip.reset()
    await chip.config(0, 0, 0)
    chip.set(CS, 0)
    await chip.cycles(8)
    for _ in range(3):
        chip.set(SCK, 1)
        await chip.cycles(6)
        chip.set(SCK, 0)
        await chip.cycles(6)
    chip.set(CS, 1)
    await chip.cycles(10)
    await master_model(chip, 0, 0, [0xC3])
    assert await chip.read_all() == [0xC3]


@cocotb.test()
async def test_receive_overflow(dut):
    """The 17th byte into a full receive FIFO is dropped and flagged."""
    chip = Chip(dut)
    await chip.reset()
    await chip.config(0, 0, 0)
    await master_model(chip, 0, 0, list(range(17)), half=4)
    assert await chip.flag(RX_FULL) == 1
    assert await chip.flag(OVERFLOW) == 1
    assert await chip.read_all() == list(range(16))
    await chip.config(0, 0, 0)
    assert await chip.flag(OVERFLOW) == 0, "CFG must clear the overflow flag"


@cocotb.test()
async def test_config_ignored_while_busy(dut):
    """A CFG strobe in the middle of a transfer must not change the role."""
    chip = Chip(dut)
    await chip.reset()
    await chip.config(0, 0, 0)
    chip.set(CS, 0)
    await chip.cycles(8)
    await chip.config(1, 0, 0)
    assert await chip.flag(IS_MASTER) == 0
    assert int(dut.uio_oe.value) == 0b0100
