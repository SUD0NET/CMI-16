#!/usr/bin/env python3
"""
CMI/16 Simulator
"""
import argparse
import math
import struct

def bf16_to_f32(b):
    return struct.unpack(">f", struct.pack(">I", (b & 0xFFFF) << 16))[0]

def f32_to_bf16(f):
    f = float(f)
    try:
        u = struct.unpack(">I", struct.pack(">f", f))[0]
    except OverflowError:
        u = 0x7F800000 if f > 0 else 0xFF800000
    rounding = 0x7FFF + ((u >> 16) & 1)
    return ((u + rounding) >> 16) & 0xFFFF

MBOX_DEPTH = 4
IMEM_WORDS = 512
MEM_CS_FLASH, MEM_MOSI, MEM_MISO, MEM_SCK, MEM_CS_RAM = 0x01, 0x02, 0x04, 0x08, 0x40
MEM_OE = MEM_CS_FLASH | MEM_MOSI | MEM_SCK | MEM_CS_RAM
MEM_BURST = 8

class SPIMemory:
    def __init__(self, words=None, cs=MEM_CS_RAM, writable=True):
        self.words = dict(words or {})
        self.cs, self.writable = cs, writable
        self.miso = 1
        self._sck = 0
        self._bits = []

    def __call__(self, sim):
        oe, out = sim.uio_oe, sim.uio_out
        if not oe & self.cs or out & self.cs:
            self._bits, self._sck, self.miso = [], 0, 1
            return self.miso
        sck = 1 if out & MEM_SCK else 0
        n = len(self._bits)
        if sck and not self._sck:
            self._bits.append(1 if out & MEM_MOSI else 0)
            n += 1
            if self.writable and n >= 48 and n % 16 == 0 and self._field(0, 8) == 0x02:
                self.words[(self._field(8, 32) >> 1) + (n - 48) // 16] = self._field(n - 16, n)
        elif not sck and n >= 32 and self._field(0, 8) == 0x03:
            word = self.words.get((self._field(8, 32) >> 1) + (n - 32) // 16, 0)
            self.miso = (word >> (15 - (n - 32) % 16)) & 1
        self._sck = sck
        return self.miso

    def _field(self, a, b):
        return int("".join(map(str, self._bits[a:b])), 2)

class Shifter:
    def __init__(self):
        self.cfg = self.pins = self.period = self.frac = 0
        self.tx = self.hold = None
        self.armed = False
        self.rx_start = None
        self.rx_offset = 0
        self.rx_bits = []
        self.rx_data = 0
        self.rx_ready = 0
        self.last_in = 1
        self.line = 0

    @property
    def active(self):
        return self.tx is not None or self.armed

    def status(self):
        return self.rx_ready | (2 if self.hold is None else 0) | (4 if self.tx is None else 0)

    def _edge(self, i):
        return (i * ((self.period << 16) | self.frac)) >> 16

    def _order(self, value, n):
        return [(value >> (n - 1 - i if self.cfg & 0x10 else i)) & 1 for i in range(n)]

    def _value(self, bits):
        return sum(b << (len(bits) - 1 - i if self.cfg & 0x10 else i) for i, b in enumerate(bits))

    def send(self, value, now):
        if self.period < 2:
            raise RuntimeError("SSEND needs SPERIOD! of at least 2")
        if self.tx is None:
            self._begin(value, now)
        elif self.hold is None:
            self.hold = value
        else:
            raise RuntimeError("SSEND while the holding register is full")

    def _begin(self, value, start):
        self.tx = dict(start=start, i=0, bits=self._order(value, (self.cfg & 15) + 1), got=[])

    def arm(self, offset, sim):
        self.armed, self.rx_start, self.rx_offset = True, None, offset
        self.last_in = (sim.pins_in >> ((self.pins >> 4) & 15)) & 1

    def tick(self, sim, t):
        out, inp, clk = self.pins & 15, (self.pins >> 4) & 15, (self.pins >> 8) & 15
        clocked, cpol, cpha = self.cfg & 0x80, (self.cfg >> 8) & 1, (self.cfg >> 9) & 1
        coding = (self.cfg >> 5) & 3
        level = (sim.pins_in >> inp) & 1

        def drive(pin, v):
            sim._write_pins(v << pin, 1 << pin)

        tx = self.tx
        if tx is not None and t == tx["start"] + self._edge(tx["i"] + 1):
            tx["i"] += 1
            if tx["i"] == len(tx["bits"]):
                if clocked:
                    drive(clk, cpol)
                    self.rx_data, self.rx_ready = self._value(tx["got"]), 1
                self.tx = None
                if self.hold is not None:
                    self._begin(self.hold, t)
                    self.hold = None
                tx = self.tx
        if tx is not None:
            a = tx["start"] + self._edge(tx["i"])
            mid = (a + tx["start"] + self._edge(tx["i"] + 1)) // 2
            bit = tx["bits"][tx["i"]]
            if t == a:
                if coding == 1:
                    self.line ^= bit ^ 1
                elif coding == 2:
                    self.line = bit ^ 1
                else:
                    self.line = bit
                drive(out, self.line)
                if clocked:
                    drive(clk, cpol ^ cpha)
            if t == mid:
                if coding == 2:
                    self.line = bit
                    drive(out, bit)
                if clocked:
                    drive(clk, cpol ^ cpha ^ 1)
                    tx["got"].append(level)

        if self.armed:
            if self.rx_start is None:
                rising = (self.cfg >> 10) & 1
                if level != self.last_in and level == rising:
                    self.rx_start, self.rx_bits = t, []
            if self.rx_start is not None and t == self.rx_start + self.rx_offset + self._edge(len(self.rx_bits)):
                self.rx_bits.append(level)
                if len(self.rx_bits) == (self.cfg >> 12) + 1:
                    self.rx_data, self.rx_ready = self._value(self.rx_bits), 1
                    self.rx_start = None
                    self.armed = bool(self.cfg & 0x800)
        self.last_in = level


class CMI16Sim:
    def __init__(self, words, mem_size=512, dmem_size=512, rstack_max=12, sync_stages=0):
        self.sync_stages = sync_stages
        self.stall = 0
        self._pending = []
        self.mem_size = mem_size
        self.dmem_size = dmem_size
        self.rstack_max = rstack_max
        self.mem = [0] * mem_size
        for i, w in enumerate(words[:mem_size]):
            self.mem[i] = w & 0xFFFF
        self.dmem = [0] * dmem_size
        self.dmem_addr = 0
        self.last_edge_ts = 0
        self.pc = 0
        self.dstack = []
        self.rstack = []
        self.cflag = 0
        self.uo_out = 0x80
        self.uio_out = 0x00
        self.uio_oe = 0x00
        self._pins_in = 0x0080
        self.crc_poly = 0x1021
        self.crc_state = 0xFFFF
        self.shift = Shifter()
        self.shift_time = 0
        self.xfer = None
        self.bus = [None]
        self._raw = 0x0080
        self.cycles = 0
        self.pin_mask = 0xFFFF
        self.edge_mask = 0x0078
        self.timeout = 0
        self.wait_limit = None
        self.t_period = 0
        self.t_frac = 0
        self.t_next = 0
        self.t_late = 0
        self.crc_lo = 0
        self.crc_poly_lo = 0
        self.dmem_wr_end = None
        self.xaddr = 0
        self.mbox = []
        self.peer = None

    def _write_pins(self, value, mask):
        mask &= self.pin_mask
        pins = self.uo_out | (self.uio_out << 8)
        pins = (pins & ~mask) | (value & mask)
        self.uo_out = pins & 0xFF
        self.uio_out = (pins >> 8) & 0xFF

    def _idle(self, n):
        if self.sync_stages:
            self.stall += n
        else:
            self.cycles += n

    @property
    def pins_in(self):
        return self._pins_in

    @pins_in.setter
    def pins_in(self, val):
        val &= 0xFFFF
        self._raw = val
        if self.sync_stages and self.cycles:
            if val != (self._pending[-1][1] if self._pending else self._pins_in):
                self._pending.append((self.cycles, val))
        else:
            self._apply_pins(val, self.cycles)

    def _apply_pins(self, val, when):
        if ((val ^ self._pins_in) & self.edge_mask) != 0:
            self.last_edge_ts = when & 0xFFFF
        self._pins_in = val

    def pop(self):
        if not self.dstack:
            raise RuntimeError(f"dstack underflow at pc=0x{self.pc:03X}")
        return self.dstack.pop()

    def push(self, val):
        if len(self.dstack) >= 12:
            raise RuntimeError(f"dstack overflow at pc=0x{self.pc:03X}")
        self.dstack.append(val & 0xFFFF)

    def rpop(self):
        if not self.rstack:
            raise RuntimeError(f"rstack underflow at pc=0x{self.pc:03X}")
        return self.rstack.pop()

    def rpush(self, val):
        if len(self.rstack) >= self.rstack_max:
            raise RuntimeError(f"rstack overflow at pc=0x{self.pc:03X}")
        self.rstack.append(val & 0xFFFF)

    def _sync(self, now):
        while self._pending and self._pending[0][0] + self.sync_stages <= now:
            t, val = self._pending.pop(0)
            self._apply_pins(val, t + self.sync_stages)

    def peek(self):
        if not self.dstack:
            raise RuntimeError(f"dstack underflow at pc=0x{self.pc:03X}")
        return self.dstack[-1]

    @property
    def tos(self):
        return self.dstack[-1] if self.dstack else 0

    def crc_step(self, bit):
        state = (self.crc_state << 16) | self.crc_lo
        msb = (state >> 31) & 1
        state = ((state << 1) & 0xFFFFFFFF) ^ (((self.crc_poly << 16) | self.crc_poly_lo) if (msb ^ bit) else 0)
        self.crc_state, self.crc_lo = state >> 16, state & 0xFFFF

    def _spi(self, cs, command, address, writes=(), reads=0):
        saved = self.uio_out & MEM_OE, self.uio_oe & MEM_OE
        idle = MEM_CS_FLASH | MEM_CS_RAM
        header = (command << 24) | ((address << 1) & 0xFFFFFF)
        bits = [(header >> i) & 1 for i in range(31, -1, -1)]
        for w in writes:
            bits += [(w >> i) & 1 for i in range(15, -1, -1)]
        bits += [0] * (16 * reads)
        got = []
        for i, b in enumerate(bits):
            low = (idle & ~cs) | (MEM_MOSI if b else 0)
            for sck in (0, MEM_SCK):
                self.uio_out = (self.uio_out & ~MEM_OE) | low | sck
                self.uio_oe |= MEM_OE
                if sck and i >= len(bits) - 16 * reads:
                    got.append(1 if self._raw & (MEM_MISO << 8) else 0)
                yield
        self.uio_out = (self.uio_out & ~MEM_OE) | idle
        yield
        self.uio_out = (self.uio_out & ~MEM_OE) | saved[0]
        self.uio_oe = (self.uio_oe & ~MEM_OE) | saved[1]
        return [int("".join(map(str, got[i:i + 16])), 2) for i in range(0, len(got), 16)]

    def _mem_target(self):
        flash = (self.xaddr >> 23) & 1
        return (MEM_CS_FLASH if flash else MEM_CS_RAM), self.xaddr & 0x7FFFFF

    def _advance(self, count):
        self.xaddr = (self.xaddr & 0x800000) | ((self.xaddr + count) & 0x7FFFFF)

    def _x_read(self):
        cs, address = self._mem_target()
        self._advance(1)
        words = yield from self._spi(cs, 0x03, address, reads=1)
        self.push(words[0])

    def _x_write(self, value):
        cs, address = self._mem_target()
        self._advance(1)
        yield from self._spi(cs, 0x02, address, writes=(value,))

    def _x_load(self, dest, count):
        while count:
            n = min(count, MEM_BURST)
            cs, address = self._mem_target()
            words = yield from self._spi(cs, 0x03, address, reads=n)
            for w in words:
                self.mem[dest % self.mem_size] = w
                dest += 1
            self._advance(n)
            count -= n

    def step(self):
        start = self.cycles
        self._execute()
        if (self.shift.active or self.xfer) and self.cycles - start > 1:
            self.stall += self.cycles - start - 1
            self.cycles = start + 1
        for t in range(max(self.shift_time, start), self.cycles):
            if self.shift.active:
                self.shift.tick(self, t)
        self.shift_time = self.cycles

    def _execute(self):
        if self.stall:
            self._sync(self.cycles)
            self.stall -= 1
            self.cycles += 1
            return

        if self.xfer:
            self._sync(self.cycles)
            if self.bus[0] in (None, self):
                self.bus[0] = self
                try:
                    next(self.xfer)
                except StopIteration:
                    self.xfer, self.bus[0] = None, None
                    return self._execute()
            self.cycles += 1
            return

        w0 = self.mem[self.pc]
        length = (w0 >> 15) & 1
        pred = (w0 >> 13) & 3
        op = (w0 >> 9) & 0xF
        flow = (w0 >> 6) & 7
        sval = (w0 >> 3) & 7
        smsk = w0 & 7
        no_imm = op in (0x6, 0x7, 0xA, 0xB, 0xC, 0xD, 0xE) or (op == 0xF and (smsk, sval) == (2, 7))
        wide = length and not no_imm
        imm = self.mem[(self.pc + 1) % self.mem_size] if wide else 0
        op_b = imm if wide else self.tos

        self._sync(self.cycles + wide)
        self.cycles += 2 if wide else 1

        next_pc = (self.pc + (2 if wide else 1)) % self.mem_size

        pred_ok = (
            (pred == 0) or
            (pred == 1 and self.cflag == 1) or
            (pred == 2 and self.cflag == 0) or
            (pred == 3 and self.peek() == 0)
        )

        if not pred_ok:
            self.pc = next_pc
            return

        if op != 0xF:
            self._write_pins(sval, smsk)

        # execute OP unless FLOW consumes stack operands directly
        flow_consumes = (
            (not wide and flow in (2, 5, 7)) or
            flow in (3, 4, 6) or
            (wide and flow in (2, 5, 7) and op == 0x0)
        )

        if not flow_consumes:
            if op == 0x0 and length:
                self.push(imm)
            elif op == 0x1:
                b = imm if length else self.pop()
                a = self.pop()
                r = a + b
                self.cflag = (r >> 16) & 1
                self.push(r)
            elif op == 0x2:
                b = imm if length else self.pop()
                a = self.pop()
                r = (a - b) & 0x1FFFF
                self.cflag = (r >> 16) & 1
                self.push(r)
            elif op == 0x3:
                b = imm if length else self.pop()
                self.push(self.pop() & b)
            elif op == 0x4:
                b = imm if length else self.pop()
                self.push(self.pop() | b)
            elif op == 0x5:
                b = imm if length else self.pop()
                self.push(self.pop() ^ b)
            elif op == 0x6:
                a = self.pop()
                nc = (a >> 15) & 1
                self.push(((a << 1) | (self.cflag if length else 0)) & 0xFFFF)
                self.cflag = nc
            elif op == 0x7:
                a = self.pop()
                nc = a & 1
                self.push(((a >> 1) | ((self.cflag if length else 0) << 15)) & 0xFFFF)
                self.cflag = nc
            elif op == 0x8:
                if length:
                    self.cflag = 1 if (self.peek() & imm) else 0
                else:
                    b, a = self.pop(), self.pop()
                    self.push(0xFFFF if a == b else 0)
            elif op == 0x9:
                self.push((self.peek() & imm) if length else self.peek())
            elif op == 0xA:
                self.pop()
                if length:
                    self.pop()
            elif op == 0xB:
                if length:
                    a = self.pop()
                    self.push(int(f"{a:016b}"[::-1], 2))
                else:
                    b, a = self.pop(), self.pop()
                    self.push(b); self.push(a)
            elif op == 0xC:
                self._idle(1)
                b, a = bf16_to_f32(self.pop()), bf16_to_f32(self.pop())
                self.push(f32_to_bf16(a + b if length else a * b))
            elif op == 0xD:
                self._idle(1)
                a = self.pop()
                if length:
                    fval = bf16_to_f32(a)
                    if math.isnan(fval):
                        ival = 0
                    elif fval >= 32767.0:
                        ival = 0x7FFF
                    elif fval <= -32768.0:
                        ival = 0x8000
                    else:
                        ival = int(fval) & 0xFFFF
                    self.push(ival)
                else:
                    sa = a - 0x10000 if (a & 0x8000) else a
                    self.push(f32_to_bf16(sa))
            elif op == 0xE:
                if length:
                    byte = self.peek() & 0xFF
                    for i in range(7, -1, -1):
                        self.crc_step((byte >> i) & 1)
                else:
                    self.crc_step(self.cflag)
            elif op == 0xF:
                if smsk == 0:
                    if sval == 0:
                        v = imm if length else self.pop()
                        self._write_pins(v, 0xFFFF)
                    elif sval == 1:
                        v = imm if length else self.pop()
                        m = self.pin_mask >> 8
                        self.uio_oe = (self.uio_oe & ~m) | (v & m)
                    elif sval == 2:
                        self.crc_poly = imm if length else self.pop()
                        self.crc_poly_lo = 0
                    elif sval == 3:
                        self.crc_state = imm if length else self.pop()
                        self.crc_lo = 0
                    elif sval == 4:
                        if not length:
                            self.push(self.pins_in)
                    elif sval == 5:
                        if not length:
                            self.push(self.crc_state)
                    elif sval == 6:
                        self.rpush(self.pop())
                    elif sval == 7:
                        self.push(self.rpop())
                elif smsk == 1:
                    if sval == 0:
                        v = imm if length else self.pop()
                        self.dmem_addr = v % self.dmem_size
                    elif sval == 1:
                        v = imm if length else self.pop()
                        self.dmem[self.dmem_addr] = v & 0xFFFF
                        self.dmem_addr = (self.dmem_addr + 1) % self.dmem_size
                        self.dmem_wr_end = self.cycles
                    elif sval == 2 and not length:
                        if self.dmem_wr_end == self.cycles - 1:
                            self._idle(1)
                        self.push(self.dmem[self.dmem_addr])
                        self.dmem_addr = (self.dmem_addr + 1) % self.dmem_size
                    elif sval == 3 and not length:
                        self.push(self.last_edge_ts)
                elif smsk == 2:
                    if sval == 7:
                        if length:
                            self.push(self.t_late)
                            self.t_late = 0
                        else:
                            target = self.t_next >> 16
                            if self.cycles <= target:
                                self._idle(target - self.cycles)
                            else:
                                self.t_late = 1
                            self.t_next += (self.t_period << 16) | self.t_frac
                    else:
                        v = imm if length else self.pop()
                        if sval == 0:
                            self._write_pins(0xFFFF, v)
                        elif sval == 1:
                            self._write_pins(0, v)
                        elif sval == 2:
                            self._write_pins(~(self.uo_out | (self.uio_out << 8)), v)
                        elif sval == 3:
                            self.pin_mask = v
                        elif sval == 4:
                            self.t_period = v
                        elif sval == 5:
                            self.t_frac = v
                        elif sval == 6:
                            self.t_next = (self.cycles + v) << 16
                elif smsk == 3:
                    if sval == 0:
                        self.timeout = imm if length else self.pop()
                    elif sval == 1:
                        self.edge_mask = imm if length else self.pop()
                    elif sval == 2:
                        v = self.pop()
                        self.push((v >> 8) | (v << 8))
                    elif sval == 3:
                        a = self.pop()
                        b = self.peek()
                        self.push(a)
                        self.push(b)
                    elif sval == 4:
                        self.crc_poly_lo = imm if length else self.pop()
                    elif sval == 5:
                        self.crc_lo = imm if length else self.pop()
                    elif sval == 6:
                        self.push(self.crc_lo)
                    elif sval == 7:
                        self.push(self.cycles - 1)
                elif smsk == 4:
                    if sval == 0:
                        v = imm if length else self.pop()
                        self.xaddr = (self.xaddr & ~0xFFFF) | v
                    elif sval == 1:
                        v = imm if length else self.pop()
                        self.xaddr = (self.xaddr & 0xFFFF) | ((v & 0xFF) << 16)
                    elif sval == 2:
                        self.xfer = self._x_read()
                    elif sval == 3:
                        self.xfer = self._x_write(imm if length else self.pop())
                    elif sval == 4:
                        dest = imm if length else self.pop()
                        self.xfer = self._x_load(dest, self.pop())
                    elif sval == 5:
                        v = imm if length else self.pop()
                        if self.peer is None or len(self.peer.mbox) >= MBOX_DEPTH:
                            raise RuntimeError(f"MBOX! with no room at pc=0x{self.pc:03X}")
                        self.peer.mbox.append(v)
                    elif sval == 6:
                        self.push(self.mbox.pop(0) if self.mbox else 0)
                    elif sval == 7:
                        room = self.peer is not None and len(self.peer.mbox) < MBOX_DEPTH
                        self.push((1 if self.mbox else 0) | (2 if room else 0))
                elif smsk == 5:
                    sh = self.shift
                    if sval == 5:
                        self.push(sh.rx_data)
                        sh.rx_ready = 0
                    elif sval == 7:
                        self.push(sh.status())
                    else:
                        v = imm if length else self.pop()
                        if sval == 0:
                            sh.cfg = v
                        elif sval == 1:
                            sh.pins = v
                        elif sval == 2:
                            sh.period = v
                        elif sval == 3:
                            sh.frac = v
                        elif sval == 4:
                            sh.send(v, self.cycles)
                        elif sval == 6:
                            sh.arm(v, self)

        # execute FLOW
        if flow == 1:  # RET
            next_pc = self.rpop() % self.mem_size
        elif flow == 2:  # JMP
            if not wide:
                self.pop()
            next_pc = op_b % self.mem_size
        elif flow == 3:  # JZ
            cond = self.pop()
            tgt = imm if wide else self.pop()
            if cond == 0:
                next_pc = tgt % self.mem_size
        elif flow == 4:  # DJNZ
            val = self.pop()
            if val != 1:
                self.push((val - 1) & 0xFFFF)
                if wide:
                    next_pc = imm % self.mem_size
                else:
                    if not self.rstack:
                        raise RuntimeError(f"rstack underflow on DJNZ at pc=0x{self.pc:03X}")
                    next_pc = self.rstack[-1] % self.mem_size
            elif not wide:
                self.rpop()
        elif flow == 5:  # CALL
            if not wide:
                self.pop()
            self.rpush(next_pc)
            next_pc = op_b % self.mem_size
        elif flow == 6:  # WAIT
            if wide:
                if not self.dstack:
                    raise RuntimeError(f"dstack underflow on WAIT at pc=0x{self.pc:03X}")
                mask = self.tos
                val = imm
            else:
                if len(self.dstack) < 2:
                    raise RuntimeError(f"dstack underflow on WAIT at pc=0x{self.pc:03X}")
                mask = self.dstack[-1]
                val = self.dstack[-2]
            missed = ((self.pins_in ^ val) & mask) != 0
            if self.timeout and self.wait_limit is None:
                self.wait_limit = self.cycles + self.timeout * 16
            expired = missed and self.timeout and self.cycles >= self.wait_limit
            if missed and not expired:
                if wide:
                    self.cycles -= 1
                next_pc = self.pc
            else:
                if self.timeout:
                    self.cflag = 1 if expired else 0
                self.wait_limit = None
                self.pop()
                if not wide:
                    self.pop()
        elif flow == 7:  # DELAY
            cnt = imm if wide else self.pop()
            self._idle(cnt)

        self.pc = next_pc

class CMI16Dual:
    def __init__(self, words0, words1, **kwargs):
        self.cores = (CMI16Sim(words0, **kwargs), CMI16Sim(words1, **kwargs))
        a, b = self.cores
        a.peer, b.peer = b, a
        b.bus = a.bus
        b.pin_mask = 0
        b.uo_out = 0

    def step(self):
        min(self.cores, key=lambda c: c.cycles).step()

    @property
    def cycles(self):
        return min(c.cycles for c in self.cores)

    @property
    def pins_in(self):
        return self.cores[0].pins_in

    @pins_in.setter
    def pins_in(self, val):
        for c in self.cores:
            c.pins_in = val

    def _merge(self, name, shift):
        out = 0
        for c in self.cores:
            out |= getattr(c, name) & (c.pin_mask >> shift) & 0xFF
        owner = self.cores[0].bus[0]
        if owner and shift:
            out = (out & ~MEM_OE) | (getattr(owner, name) & MEM_OE)
        return out

    @property
    def uo_out(self):
        return self._merge("uo_out", 0)

    @property
    def uio_out(self):
        return self._merge("uio_out", 8)

    @property
    def uio_oe(self):
        return self._merge("uio_oe", 8)

class Loader:
    def __init__(self, cores, flash_boot_words=IMEM_WORDS):
        self.cores = cores
        self.words = flash_boot_words
        self.mode = None
        self.count = self.shreg = self.nbits = self.sck = 0
        self.done = False
        self.cycles = 0
        self._job = None

    def step(self):
        pins = self.cores[0]._raw
        self.cycles += 1
        if self.mode is None:
            self.mode = "host" if pins & 1 else "flash"
            if self.mode == "flash":
                self._job = self._from_flash()
        if self.mode == "flash":
            try:
                next(self._job)
            except StopIteration:
                self._start()
            return
        sck = (pins >> 1) & 1
        if not pins & 1:
            self._start()
        elif sck and not self.sck:
            self.shreg = ((self.shreg << 1) | ((pins >> 2) & 1)) & 0xFFFF
            self.nbits += 1
            if self.nbits % 16 == 0:
                core, addr = divmod(self.count, IMEM_WORDS)
                if core < len(self.cores):
                    self.cores[core].mem[addr] = self.shreg
                self.count += 1
        self.sck = sck

    def _from_flash(self):
        boot = self.cores[0]
        for n, core in enumerate(self.cores):
            words = yield from boot._spi(MEM_CS_FLASH, 0x03, n * IMEM_WORDS, reads=self.words)
            core.mem[:len(words)] = words

    def _start(self):
        self.done = True
        for c in self.cores:
            c.cycles = c.shift_time = self.cycles

def read_hex(path):
    with open(path) as f:
        return [int(line, 16) for line in f if line.strip()]

def main(argv=None):
    ap = argparse.ArgumentParser(description="CMI/16 Simulator")
    ap.add_argument("hexfile")
    ap.add_argument("--core1", help="hex file for the second core")
    ap.add_argument("--steps", type=int, default=100)
    ap.add_argument("--ram", help="hex image of external RAM")
    ap.add_argument("--flash", help="hex image of external flash")
    ap.add_argument("--stim", help="lines of 'cycle pins' (pins in hex, ui low byte, uio high)")
    ap.add_argument("--sync", type=int, default=0, help="input synchroniser stages")
    ap.add_argument("--trace", action="store_true", help="print one line per step")
    args = ap.parse_args(argv)
    if args.core1:
        sim = CMI16Dual(read_hex(args.hexfile), read_hex(args.core1), sync_stages=args.sync)
        cores = sim.cores
    else:
        sim = CMI16Sim(read_hex(args.hexfile), sync_stages=args.sync)
        cores = (sim,)
    devices = []
    for path, cs, writable in ((args.ram, MEM_CS_RAM, True), (args.flash, MEM_CS_FLASH, False)):
        if path:
            devices.append(SPIMemory(dict(enumerate(read_hex(path))), cs, writable))
    stim = []
    if args.stim:
        with open(args.stim) as f:
            stim = sorted((int(c), int(v, 16)) for c, v in (line.split() for line in f if line.strip()))
    level = 0x0080
    for _ in range(args.steps):
        while stim and stim[0][0] <= sim.cycles:
            level = stim.pop(0)[1]
        pins = level
        for d in devices:
            if not d(sim):
                pins &= ~(MEM_MISO << 8)
            elif sim.uio_oe & MEM_SCK:
                pins |= MEM_MISO << 8
        sim.pins_in = pins
        sim.step()
        if args.trace:
            state = " ".join(f"pc{n}={c.pc:03X} tos{n}={c.tos:04X} c{n}={c.cflag}" for n, c in enumerate(cores))
            print(f"{sim.cycles:8d} {state} uo={sim.uo_out:02X} uio={sim.uio_out:02X} oe={sim.uio_oe:02X}")
    for n, c in enumerate(cores):
        print(f"core {n}: cycles: {c.cycles} | pc: 0x{c.pc:03X} | stack: {[hex(x) for x in c.dstack]} | crc: 0x{c.crc_state:04X}")
    print(f"uo_out: 0x{sim.uo_out:02X} | uio_out: 0x{sim.uio_out:02X} | uio_oe: 0x{sim.uio_oe:02X}")

if __name__ == "__main__":
    main()
