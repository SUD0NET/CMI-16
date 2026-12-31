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
    u = struct.unpack(">I", struct.pack(">f", float(f)))[0]
    rounding = 0x7FFF + ((u >> 16) & 1)
    return ((u + rounding) >> 16) & 0xFFFF

class CMI16Sim:
    def __init__(self, words, mem_size=512, dmem_size=512, rstack_max=12, sync_stages=0, edge_mask=0x1F78):
        self.mem_size = mem_size
        self.dmem_size = dmem_size
        self.rstack_max = rstack_max
        self.sync_stages = sync_stages
        self.edge_mask = edge_mask & 0xFFFF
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
        self._pins_raw = 0x0080
        self._pins_pipe = [0x0080] * max(1, sync_stages)
        self._pins_in = 0x0080
        self.crc_poly = 0x1021
        self.crc_state = 0xFFFF
        self.ser_div = 1
        self.ser_tx_buf = []
        self.ser_rx_buf = []
        self.cycles = 0

    def _advance_pins(self, elapsed):
        if self.sync_stages <= 0:
            return
        for k in range(elapsed):
            nxt = self._pins_pipe[-1]
            self._pins_pipe = [self._pins_raw] + self._pins_pipe[:-1]
            if ((nxt ^ self._pins_in) & self.edge_mask) != 0:
                self.last_edge_ts = (self.cycles + k) & 0xFFFF
            self._pins_in = nxt

    @property
    def pins_in(self):
        return self._pins_in

    @pins_in.setter
    def pins_in(self, val):
        val &= 0xFFFF
        self._pins_raw = val
        if self.sync_stages <= 0:
            if ((val ^ self._pins_in) & self.edge_mask) != 0:
                self.last_edge_ts = self.cycles & 0xFFFF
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

    @property
    def tos(self):
        return self.dstack[-1] if self.dstack else 0

    @property
    def ser_stat(self):
        rx_avail = 1 if self.ser_rx_buf else 0
        tx_ready = 1 << 1
        return rx_avail | tx_ready

    def crc_step(self, bit):
        msb = (self.crc_state >> 15) & 1
        self.crc_state = ((self.crc_state << 1) & 0xFFFF) ^ (self.crc_poly if (msb ^ bit) else 0)

    def step(self):
        w0 = self.mem[self.pc]
        length = (w0 >> 15) & 1
        pred = (w0 >> 13) & 3
        op = (w0 >> 9) & 0xF
        flow = (w0 >> 6) & 7
        sval = (w0 >> 3) & 7
        smsk = w0 & 7
        imm = self.mem[(self.pc + 1) % self.mem_size] if length else 0
        op_b = imm if length else self.tos

        if length:
            self._advance_pins(1)
            self.cycles += 1

        next_pc = (self.pc + (2 if length else 1)) % self.mem_size

        pred_ok = (
            (pred == 0) or
            (pred == 1 and self.cflag == 1) or
            (pred == 2 and self.cflag == 0) or
            (pred == 3 and self.tos == 0)
        )

        if not pred_ok:
            self._advance_pins(1)
            self.cycles += 1
            self.pc = next_pc
            return

        if op != 0xF:
            self.uo_out = (self.uo_out & ~smsk) | (sval & smsk)

        # execute OP unless FLOW consumes stack operands directly
        flow_consumes = (
            (not length and flow in (2, 5, 7)) or
            flow in (3, 4, 6) or
            (length and flow in (2, 5, 7) and op == 0x0)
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
                    self.cflag = 1 if (self.tos & imm) else 0
                else:
                    b, a = self.pop(), self.pop()
                    self.push(0xFFFF if a == b else 0)
            elif op == 0x9:
                self.push((self.tos & imm) if length else self.tos)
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
                b, a = bf16_to_f32(self.pop()), bf16_to_f32(self.pop())
                self.push(f32_to_bf16(a + b if length else a * b))
            elif op == 0xD:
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
                    byte = self.tos & 0xFF
                    for i in range(7, -1, -1):
                        self.crc_step((byte >> i) & 1)
                else:
                    self.crc_step(self.cflag)
            elif op == 0xF:
                if smsk == 0:
                    if sval == 0:
                        v = imm if length else self.pop()
                        self.uo_out = v & 0xFF
                        self.uio_out = (v >> 8) & 0xFF
                    elif sval == 1:
                        v = imm if length else self.pop()
                        self.uio_oe = v & 0xFF
                    elif sval == 2:
                        self.crc_poly = imm if length else self.pop()
                    elif sval == 3:
                        self.crc_state = imm if length else self.pop()
                    elif sval == 4:
                        if length:
                            self.ser_tx_buf.append(imm & 0xFF)
                        else:
                            self.push(self.pins_in)
                    elif sval == 5:
                        if length:
                            self.ser_div = imm & 0xFFFF
                        else:
                            self.push(self.crc_state)
                    elif sval == 6:
                        if length:
                            self.push(self.ser_rx_buf.pop(0) if self.ser_rx_buf else 0)
                        else:
                            self.rpush(self.pop())
                    elif sval == 7:
                        if length:
                            self.push(self.ser_stat)
                        else:
                            self.push(self.rpop())
                elif smsk == 1:
                    if sval == 0:
                        v = imm if length else self.pop()
                        self.dmem_addr = v % self.dmem_size
                    elif sval == 1:
                        v = imm if length else self.pop()
                        self.dmem[self.dmem_addr] = v & 0xFFFF
                        self.dmem_addr = (self.dmem_addr + 1) % self.dmem_size
                    elif sval == 2 and not length:
                        self.push(self.dmem[self.dmem_addr])
                        self.dmem_addr = (self.dmem_addr + 1) % self.dmem_size
                    elif sval == 3 and not length:
                        self.push(self.last_edge_ts)

        extra_cycles = 0

        # execute FLOW
        if flow == 1:  # RET
            next_pc = self.rpop() % self.mem_size
        elif flow == 2:  # JMP
            if not length:
                self.pop()
            next_pc = op_b % self.mem_size
        elif flow == 3:  # JZ
            cond = self.pop()
            tgt = imm if length else self.pop()
            if cond == 0:
                next_pc = tgt % self.mem_size
        elif flow == 4:  # DJNZ
            val = self.pop()
            if val != 1:
                self.push((val - 1) & 0xFFFF)
                if length:
                    next_pc = imm % self.mem_size
                else:
                    if not self.rstack:
                        raise RuntimeError(f"rstack underflow on DJNZ at pc=0x{self.pc:03X}")
                    next_pc = self.rstack[-1] % self.mem_size
            elif not length:
                self.rpop()
        elif flow == 5:  # CALL
            if not length:
                self.pop()
            self.rpush(next_pc)
            next_pc = op_b % self.mem_size
        elif flow == 6:  # WAIT
            if length:
                if not self.dstack:
                    raise RuntimeError(f"dstack underflow on WAIT at pc=0x{self.pc:03X}")
                mask = self.tos
                val = imm
            else:
                if len(self.dstack) < 2:
                    raise RuntimeError(f"dstack underflow on WAIT at pc=0x{self.pc:03X}")
                mask = self.dstack[-1]
                val = self.dstack[-2]
            if ((self.pins_in ^ val) & mask) != 0:
                if length:
                    self.cycles -= 1
                next_pc = self.pc
            else:
                self.pop()
                if not length:
                    self.pop()
        elif flow == 7:  # DELAY
            extra_cycles = imm if length else self.pop()

        self._advance_pins(1 + extra_cycles)
        self.cycles += 1 + extra_cycles
        self.pc = next_pc

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="CMI/16 Simulator")
    ap.add_argument("hexfile")
    ap.add_argument("--steps", type=int, default=100)
    ap.add_argument("--sync-stages", type=int, default=0)
    args = ap.parse_args()
    with open(args.hexfile) as f:
        words = [int(l.strip(), 16) for l in f if l.strip()]
    sim = CMI16Sim(words, sync_stages=args.sync_stages)
    for _ in range(args.steps):
        sim.step()
    print(f"cycles: {sim.cycles} | pc: 0x{sim.pc:03X} | stack: {[hex(x) for x in sim.dstack]}")
    print(f"uo_out: 0x{sim.uo_out:02X} | uio_out: 0x{sim.uio_out:02X} | uio_oe: 0x{sim.uio_oe:02X} | crc: 0x{sim.crc_state:04X}")
    if sim.ser_tx_buf:
        print(f"ser_tx: {[hex(b) for b in sim.ser_tx_buf]}")
