#!/usr/bin/env python3
"""
CMI/16 Two-Pass Assembler
"""
import argparse
import ast
import operator
import os
import sys

PREDS = {"AL": 0, "CS": 1, "CC": 2, "ZS": 3}

# (opcode, force_len1, default_sval, allows_op_imm, sys_bank)
OPS = {
    "NOP":        (0x0, False, 0, False, 0),
    "LIT":        (0x0, True,  0, True,  0),
    "ADD":        (0x1, False, 0, True,  0),
    "SUB":        (0x2, False, 0, True,  0),
    "AND":        (0x3, False, 0, True,  0),
    "OR":         (0x4, False, 0, True,  0),
    "XOR":        (0x5, False, 0, True,  0),
    "SHL":        (0x6, False, 0, False, 0),
    "ROL":        (0x6, True,  0, False, 0),
    "SHR":        (0x7, False, 0, False, 0),
    "ROR":        (0x7, True,  0, False, 0),
    "CMP":        (0x8, False, 0, False, 0),
    "TST":        (0x8, True,  0, True,  0),
    "DUP":        (0x9, False, 0, False, 0),
    "DUP_AND":    (0x9, True,  0, True,  0),
    "DROP":       (0xA, False, 0, False, 0),
    "DROP2":      (0xA, True,  0, False, 0),
    "SWAP":       (0xB, False, 0, False, 0),
    "BITREV":     (0xB, True,  0, False, 0),
    "FMUL":       (0xC, False, 0, False, 0),
    "FADD":       (0xC, True,  0, False, 0),
    "I2F":        (0xD, False, 0, False, 0),
    "F2I":        (0xD, True,  0, False, 0),
    "CRC_BIT":    (0xE, False, 0, False, 0),
    "CRC_BYTE":   (0xE, True,  0, False, 0),
    # SYS Bank 0 (SIDE_MASK = 0): core io, crc, serialiser, rstack
    "OUT!":       (0xF, False, 0, True,  0),
    "OE!":        (0xF, False, 1, True,  0),
    "CRC_POLY!":  (0xF, False, 2, True,  0),
    "CRC_INIT!":  (0xF, False, 3, True,  0),
    "IN@":        (0xF, False, 4, False, 0),
    "CRC@":       (0xF, False, 5, False, 0),
    ">R":         (0xF, False, 6, False, 0),
    "R>":         (0xF, False, 7, False, 0),
    # SYS Bank 1 (SIDE_MASK = 1): 512x16 data sram & edge timestamp
    "DMEM_ADDR!": (0xF, False, 0, True,  1),
    "DMEM_WR!":   (0xF, False, 1, True,  1),
    "DMEM_RD@":   (0xF, False, 2, False, 1),
    "TS@":        (0xF, False, 3, False, 1),
    "PINSET!":    (0xF, False, 0, True, 2),
    "PINCLR!":    (0xF, False, 1, True, 2),
    "PINTGL!":    (0xF, False, 2, True, 2),
    "PINMASK!":   (0xF, False, 3, True, 2),
    "TPERIOD!":   (0xF, False, 4, True, 2),
    "TFRAC!":     (0xF, False, 5, True, 2),
    "TSTART!":    (0xF, False, 6, True, 2),
    "TICK":       (0xF, False, 7, False, 2),
    "TLATE@":     (0xF, True, 7, False, 2),
    "TIMEOUT!":   (0xF, False, 0, True, 3),
    "EDGEMASK!":  (0xF, False, 1, True, 3),
    "SWAPB":      (0xF, False, 2, False, 3),
    "OVER":       (0xF, False, 3, False, 3),
    "CRC_POLYL!": (0xF, False, 4, True, 3),
    "CRC_INITL!": (0xF, False, 5, True, 3),
    "CRCL@":      (0xF, False, 6, False, 3),
    "TIME@":      (0xF, False, 7, False, 3),
    "XADDR!":     (0xF, False, 0, True, 4),
    "XPAGE!":     (0xF, False, 1, True, 4),
    "XRD@":       (0xF, False, 2, False, 4),
    "XWR!":       (0xF, False, 3, True, 4),
    "XLOAD":      (0xF, False, 4, True, 4),
    "MBOX!":      (0xF, False, 5, True, 4),
    "MBOX@":      (0xF, False, 6, False, 4),
    "MSTAT@":     (0xF, False, 7, False, 4),
    "SCFG!":      (0xF, False, 0, True, 5),
    "SPINS!":     (0xF, False, 1, True, 5),
    "SPERIOD!":   (0xF, False, 2, True, 5),
    "SFRAC!":     (0xF, False, 3, True, 5),
    "SSEND":      (0xF, False, 4, True, 5),
    "SRECV@":     (0xF, False, 5, False, 5),
    "SARM":       (0xF, False, 6, True, 5),
    "SSTAT@":     (0xF, False, 7, False, 5),
}

FLOWS = {
    "NEXT": 0, "RET": 1, "JMP": 2, "JZ": 3,
    "DJNZ": 4, "CALL": 5, "WAIT": 6, "DELAY": 7,
}

FLOW_USES_IMM = {2, 3, 4, 5, 6, 7}

def flow_drops_op(flow, has_imm, op_code):
    return (flow in (3, 4, 6)
            or (flow in (2, 5, 7) and (not has_imm or op_code == 0)))

def resolve_imm(tok, symbols, loc):
    value = resolve_symbol(tok, symbols, loc, mask=False)
    if not -0x8000 <= value <= 0xFFFF:
        raise SyntaxError(f"{loc}: value '{tok}' does not fit in 16 bits")
    return value & 0xFFFF

_BIN_OPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.FloorDiv: operator.floordiv,
    ast.Div: operator.floordiv,
    ast.Mod: operator.mod,
    ast.LShift: operator.lshift,
    ast.RShift: operator.rshift,
    ast.BitOr: operator.or_,
    ast.BitXor: operator.xor,
    ast.BitAnd: operator.and_,
}

_UNARY_OPS = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
    ast.Invert: operator.invert,
}

def _eval_ast(node, symbols, loc):
    if isinstance(node, ast.Constant) and isinstance(node.value, int) and not isinstance(node.value, bool):
        return node.value
    if isinstance(node, ast.Name):
        if node.id not in symbols:
            raise SyntaxError(f"{loc}: unknown symbol '{node.id}'")
        return symbols[node.id]
    if isinstance(node, ast.BinOp) and type(node.op) in _BIN_OPS:
        left, right = _eval_ast(node.left, symbols, loc), _eval_ast(node.right, symbols, loc)
        try:
            return _BIN_OPS[type(node.op)](left, right)
        except (ZeroDivisionError, ValueError, OverflowError) as e:
            raise SyntaxError(f"{loc}: bad expression ({e})")
    if isinstance(node, ast.UnaryOp) and type(node.op) in _UNARY_OPS:
        return _UNARY_OPS[type(node.op)](_eval_ast(node.operand, symbols, loc))
    raise SyntaxError(f"{loc}: unsupported expression")

def expand_includes(source_text, base_dir=".", filename="<stdin>", visited=None):
    if visited is None:
        visited = set()
    out_lines = []
    for lineno, raw in enumerate(source_text.splitlines(), 1):
        stripped = raw.split(";")[0].split("#")[0].strip()
        if stripped.lower().startswith(".include "):
            inc_path = stripped[9:].strip().strip('"').strip("'")
            full_path = os.path.abspath(os.path.join(base_dir, inc_path))
            if full_path in visited:
                raise SyntaxError(f"{filename}:{lineno}: circular .include '{inc_path}'")
            with open(full_path, "r") as f:
                out_lines.extend(
                    expand_includes(
                        f.read(),
                        os.path.dirname(full_path),
                        os.path.basename(full_path),
                        visited | {full_path},
                    )
                )
        else:
            out_lines.append((f"{filename}:{lineno}", raw))
    return out_lines

def resolve_symbol(tok, symbols, loc, mask=True):
    keep = 0xFFFF if mask else -1
    tok = tok.strip()
    if tok in symbols:
        return symbols[tok] & keep
    try:
        return int(tok, 0) & keep
    except ValueError:
        pass
    try:
        tree = ast.parse(tok, mode="eval")
        return _eval_ast(tree.body, symbols, loc) & keep
    except SyntaxError as e:
        if e.msg and loc in e.msg:
            raise
        raise SyntaxError(f"{loc}: unknown symbol or invalid literal '{tok}'")

def assemble(source_text, base_dir=".", max_words=512, filename="<stdin>"):
    symbols = {}
    parsed = []
    pc = 0

    for loc, raw in expand_includes(source_text, base_dir, filename):
        line = raw.split(";")[0].split("#")[0].strip()
        if not line:
            continue

        # .const NAME VALUE
        if line.lower().startswith(".const "):
            rest = line[7:].strip()
            toks = rest.split(None, 1)
            if len(toks) != 2:
                raise SyntaxError(f"{loc}: expected '.const NAME VALUE'")
            name = toks[0]
            if name in symbols:
                raise SyntaxError(f"{loc}: duplicate symbol '{name}'")
            symbols[name] = resolve_imm(toks[1], symbols, loc)
            continue

        if line.lower().startswith(".org "):
            target = resolve_imm(line[5:], symbols, loc)
            if target < pc:
                raise SyntaxError(f"{loc}: .org cannot move backwards")
            pc = target
            continue

        # Label:
        if line.endswith(":"):
            lbl = line[:-1].strip()
            if not lbl.isidentifier() or lbl.upper() in PREDS:
                raise SyntaxError(f"{loc}: invalid label '{lbl}'")
            if lbl in symbols:
                raise SyntaxError(f"{loc}: duplicate label '{lbl}'")
            symbols[lbl] = pc
            continue

        parts = [p.strip() for p in line.split("|")]
        head = parts[0]
        pred = 0
        if ":" in head:
            p_str, head = [x.strip() for x in head.split(":", 1)]
            p_up = p_str.upper()
            if p_up not in PREDS:
                raise SyntaxError(f"{loc}: unknown predicate '{p_str}'")
            pred = PREDS[p_up]

        tokens = head.split()
        if not tokens:
            raise SyntaxError(f"{loc}: missing opcode")
        op_str = tokens[0].upper()
        if op_str not in OPS:
            raise SyntaxError(f"{loc}: unknown opcode '{op_str}'")
        op_code, force_len1, s_val, allows_op_imm, s_mask = OPS[op_str]

        op_imm = head.split(None, 1)[1].strip() if len(tokens) > 1 else None
        if op_imm is not None and not allows_op_imm:
            raise SyntaxError(f"{loc}: opcode '{op_str}' does not accept an immediate operand")
        if force_len1 and allows_op_imm and op_imm is None:
            raise SyntaxError(f"{loc}: opcode '{op_str}' requires an immediate operand")

        flow, flow_imm = 0, None
        seen_flow, seen_side = False, False
        for mod in parts[1:]:
            m_toks = mod.split()
            if not m_toks:
                raise SyntaxError(f"{loc}: empty modifier after '|'")
            m_up = m_toks[0].upper()
            if m_up in FLOWS:
                if seen_flow:
                    raise SyntaxError(f"{loc}: duplicate FLOW modifier")
                if len(m_toks) > 2:
                    raise SyntaxError(f"{loc}: unexpected extra tokens '{' '.join(m_toks[2:])}'")
                seen_flow = True
                flow = FLOWS[m_up]
                if len(m_toks) > 1:
                    if flow not in FLOW_USES_IMM:
                        raise SyntaxError(f"{loc}: flow '{m_up}' does not accept an operand")
                    flow_imm = m_toks[1]
            elif m_up.startswith("SIDE="):
                if seen_side:
                    raise SyntaxError(f"{loc}: duplicate SIDE modifier")
                if op_code == 0xF:
                    raise SyntaxError(f"{loc}: SIDE cannot combine with SYS opcode '{op_str}'")
                if len(m_toks) > 1 or "/" not in m_up[5:]:
                    raise SyntaxError(f"{loc}: expected 'SIDE=VAL/MASK'")
                seen_side = True
                try:
                    v_s, m_s = m_up[5:].split("/")
                    v_int, m_int = int(v_s, 0), int(m_s, 0)
                except ValueError:
                    raise SyntaxError(f"{loc}: invalid SIDE values in '{mod}'")
                if not (0 <= v_int <= 7 and 0 <= m_int <= 7):
                    raise SyntaxError(f"{loc}: SIDE values must be in 0..7 in '{mod}'")
                s_val, s_mask = v_int, m_int
            else:
                raise SyntaxError(f"{loc}: unknown modifier '{mod}'")

        if op_imm is not None and flow_imm is not None:
            raise SyntaxError(f"{loc}: cannot combine opcode immediate '{op_imm}' with flow immediate '{flow_imm}'")
        if flow_imm is not None and not force_len1 and op_str != "NOP":
            raise SyntaxError(f"{loc}: '{op_str}' cannot share an immediate word with flow modifier")

        no_imm = force_len1 and not allows_op_imm
        if no_imm and flow_imm is not None:
            raise SyntaxError(f"{loc}: '{op_str}' cannot share an immediate word with flow modifier")
        imm_tok = op_imm if op_imm is not None else flow_imm
        has_imm = (force_len1 and allows_op_imm) or (imm_tok is not None)
        if op_str != "NOP" and flow_drops_op(flow, has_imm, op_code):
            raise SyntaxError(f"{loc}: '{op_str}' would never execute with this flow modifier; split into two instructions")
        parsed.append((loc, pc, raw.strip(), pred, op_code, flow, s_val, s_mask, has_imm, imm_tok, has_imm or no_imm))
        pc += 2 if has_imm else 1

    if pc > max_words:
        raise OverflowError(f"Program size ({pc} words) exceeds {max_words}-word instruction SRAM limit")

    words, listing = [], []
    for loc, pc, raw, pred, op_code, flow, s_val, s_mask, has_imm, imm_tok, l_bit in parsed:
        words.extend([0] * (pc - len(words)))
        w0 = ((1 if l_bit else 0) << 15) | (pred << 13) | (op_code << 9) | (flow << 6) | (s_val << 3) | s_mask
        words.append(w0)
        if has_imm:
            w1 = 0 if imm_tok is None else resolve_imm(imm_tok, symbols, loc)
            words.append(w1)
            listing.append(f"{pc:03X}: {w0:04X} {w1:04X}  ; {raw}")
        else:
            listing.append(f"{pc:03X}: {w0:04X}       ; {raw}")
    listing.append(f"; {len(words)} / {max_words} words ({max_words - len(words)} free)")
    return words, listing

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="CMI/16 Assembler")
    ap.add_argument("input", help="input .cmi source file")
    ap.add_argument("-o", "--output", help="output .hex file")
    ap.add_argument("--list", action="store_true", help="print listing to stdout")
    ap.add_argument("--core1", help="second .cmi file; writes a two-core boot image")
    ap.add_argument("--pad512", action="store_true", help="zero-pad .hex output to 512 words")
    args = ap.parse_args()

    def build(path):
        path = os.path.abspath(path)
        with open(path) as f:
            return assemble(f.read(), base_dir=os.path.dirname(path), filename=os.path.basename(path))

    try:
        words, listing = build(args.input)
        if args.core1:
            words1, listing1 = build(args.core1)
            words = words + [0] * (512 - len(words)) + words1
            listing += listing1
    except (SyntaxError, OverflowError, OSError) as e:
        sys.exit(f"error: {e}")

    if args.list or not args.output:
        print("\n".join(listing))
    if args.output:
        size = 1024 if args.core1 else 512
        out_words = words + [0] * (size - len(words)) if args.pad512 or args.core1 else words
        with open(args.output, "w") as f:
            for w in out_words:
                f.write(f"{w:04x}\n")
