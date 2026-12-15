"""Tiny C166/C167 assembler with label resolution (two pass).

All encodings were checked against real instructions from the 430069 binary.
Only the forms needed here are implemented.

Program = list of tuples. First element = mnemonic (upper case),
('label', name) defines a label. Label references are strings.

Segment base: the code lives in a fixed segment; JMPA/CALLS use 16-bit
offsets inside that segment (seg_off_base).

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""

# byte register nibbles
RL = {0: 0x0, 1: 0x2, 2: 0x4, 3: 0x6, 4: 0x8, 5: 0xA, 6: 0xC, 7: 0xE}
RH = {0: 0x1, 1: 0x3, 2: 0x5, 3: 0x7, 4: 0x9, 5: 0xB, 6: 0xD, 7: 0xF}

CC = {'UC': 0, 'Z': 2, 'NZ': 3, 'C': 8, 'NC': 9}

# fixed size per mnemonic
SIZE = {
    'PUSHPSW': 2, 'POPPSW': 2, 'PUSHR': 2, 'POPR': 2, 'RETS': 2, 'NOP': 2,
    'EXTP': 4, 'EXTP0': 4, 'MOVWRI': 4, 'MOVBRI': 4, 'MOVWRM': 4, 'MOVWMR': 4,
    'MOVBRM': 4, 'MOVBMR': 4, 'MOVBZRM': 4, 'MOVBRIND': 2, 'MOVBSTIND': 2, 'CMPWRI': 4, 'CMPBRI': 4,
    'CMPWRR': 2, 'CMPBRR': 2, 'ADDWRR': 2,
    'ADDS': 2, 'SUBS': 2, 'ADDBS': 2, 'SUBBS': 2, 'MOVWRR': 2, 'ORBRR': 2, 'ANDBI': 4,
    'JMPR': 2, 'JMPA': 4, 'JB': 4, 'JNB': 4, 'CALLS': 4, 'CALLSL': 4,
    'CALLR': 2, 'JMPS': 4, 'SHRI': 2,
}


def u16(v):
    return bytes([v & 0xFF, (v >> 8) & 0xFF])


def assemble(prog, base):
    """base = 16-bit Offset des ersten Bytes innerhalb seines Segments."""
    # pass 1: addresses
    labels = {}
    addr = base
    for ins in prog:
        if ins[0] == 'label':
            labels[ins[1]] = addr
            continue
        addr += SIZE[ins[0]]
    # Pass 2: Emit
    out = bytearray()
    addr = base
    for ins in prog:
        op = ins[0]
        if op == 'label':
            continue
        b = emit(ins, addr, labels)
        assert len(b) == SIZE[op], (op, len(b))
        out += b
        addr += len(b)
    return bytes(out), labels


def rel_w(target, next_addr):
    d = target - next_addr
    assert d % 2 == 0, ('odd rel', hex(target), hex(next_addr))
    r = d // 2
    assert -128 <= r <= 127, ('rel out of range', r, hex(target))
    return r & 0xFF


def emit(ins, addr, labels):
    op = ins[0]
    nxt = addr + SIZE[op]
    if op == 'PUSHPSW':
        return bytes([0xEC, 0x88])
    if op == 'POPPSW':
        return bytes([0xFC, 0x88])
    if op == 'PUSHR':
        return bytes([0xEC, 0xF0 | ins[1]])
    if op == 'POPR':
        return bytes([0xFC, 0xF0 | ins[1]])
    if op == 'RETS':
        return bytes([0xDB, 0x00])
    if op == 'NOP':
        return bytes([0xCC, 0x00])
    if op == 'EXTP':                      # EXTP #page,#1
        page = ins[1]
        return bytes([0xD7, 0x40]) + u16(page & 0x3FF)
    if op == 'EXTP0':                     # EXTP #0,#1 (survives the EXTP strip)
        return bytes([0xD7, 0x40, 0x00, 0x00])
    if op == 'MOVWRI':                    # MOV Rn,#imm16
        return bytes([0xE6, 0xF0 | ins[1]]) + u16(ins[2])
    if op == 'MOVBRI':                    # MOVB RLn,#imm8
        return bytes([0xE7, 0xF0 | RL[ins[1]], ins[2] & 0xFF, 0x00])
    if op == 'MOVWRM':                    # MOV Rn,[mem16]
        return bytes([0xF2, 0xF0 | ins[1]]) + u16(ins[2])
    if op == 'MOVWMR':                    # MOV [mem16],Rn
        return bytes([0xF6, 0xF0 | ins[1]]) + u16(ins[2])
    if op == 'MOVBRM':                    # MOVB RLn,[mem16]
        return bytes([0xF3, 0xF0 | RL[ins[1]]]) + u16(ins[2])
    if op == 'MOVBMR':                    # MOVB [mem16],RLn
        return bytes([0xF7, 0xF0 | RL[ins[1]]]) + u16(ins[2])
    if op == 'MOVBRIND':                  # MOVB RLn,[Rm]  (register indirect load)
        return bytes([0xA9, (RL[ins[1]] << 4) | ins[2]])
    if op == 'MOVBSTIND':                 # MOVB [Rm],RLn  (register indirect store)
        return bytes([0xB9, (RL[ins[1]] << 4) | ins[2]])
    if op == 'MOVBZRM':                   # MOVBZ Rn,[mem16]  (byte, zero-extend)
        return bytes([0xC2, 0xF0 | ins[1]]) + u16(ins[2])
    if op == 'CMPWRI':                    # CMP Rn,#imm16
        return bytes([0x46, 0xF0 | ins[1]]) + u16(ins[2])
    if op == 'CMPBRI':                    # CMPB RLn,#imm8
        return bytes([0x47, 0xF0 | RL[ins[1]], ins[2] & 0xFF, 0x00])
    if op == 'ADDWRR':                    # ADD Rn,Rm
        return bytes([0x00, (ins[1] << 4) | ins[2]])
    if op == 'CMPWRR':                    # CMP Rn,Rm
        return bytes([0x40, (ins[1] << 4) | ins[2]])
    if op == 'CMPBRR':                    # CMPB RLn,RLm
        return bytes([0x41, (RL[ins[1]] << 4) | RL[ins[2]]])
    if op == 'ADDS':                      # ADD Rn,#k (k 0..7)
        return bytes([0x08, (ins[1] << 4) | ins[2]])
    if op == 'SUBS':                      # SUB Rn,#k
        return bytes([0x28, (ins[1] << 4) | ins[2]])
    if op == 'ADDBS':                     # ADDB RLn,#k
        return bytes([0x09, (RL[ins[1]] << 4) | ins[2]])
    if op == 'SUBBS':                     # SUBB RLn,#k
        return bytes([0x29, (RL[ins[1]] << 4) | ins[2]])
    if op == 'MOVWRR':                    # MOV Rn,Rm
        return bytes([0xF0, (ins[1] << 4) | ins[2]])
    if op == 'ORBRR':                     # ORB RLn,RLm
        return bytes([0x71, (RL[ins[1]] << 4) | RL[ins[2]]])
    if op == 'ANDBI':                     # ANDB RLn,#imm8
        return bytes([0x67, 0xF0 | RL[ins[1]], ins[2] & 0xFF, 0x00])
    if op == 'JMPR':                      # JMPR cc,label
        return bytes([(CC[ins[1]] << 4) | 0x0D, rel_w(labels[ins[2]], nxt)])
    if op == 'JMPA':                      # JMPA cc,label (abs offset in seg)
        return bytes([0xEA, CC[ins[1]] << 4]) + u16(labels[ins[2]])
    if op == 'JB':                        # JB q.bit,label
        q, bit, lab = ins[1], ins[2], ins[3]
        return bytes([0x8A, q, rel_w(labels[lab], nxt), (bit << 4)])
    if op == 'JNB':
        q, bit, lab = ins[1], ins[2], ins[3]
        return bytes([0x9A, q, rel_w(labels[lab], nxt), (bit << 4)])
    if op == 'CALLS':                     # CALLS seg,off (literal)
        return bytes([0xDA, ins[1]]) + u16(ins[2])
    if op == 'CALLSL':                    # CALLS seg,label (abs off in seg)
        return bytes([0xDA, ins[1]]) + u16(labels[ins[2]])
    if op == 'CALLR':                     # CALLR label
        return bytes([0xBB, rel_w(labels[ins[1]], nxt)])
    if op == 'JMPS':                      # JMPS seg,off (literal; MS42 reset: FA 00 60 06)
        return bytes([0xFA, ins[1]]) + u16(ins[2])
    if op == 'SHRI':                      # SHR Rn,#k (MS42: 7C 54 = SHR R4,#5)
        return bytes([0x7C, ((ins[2] & 0xF) << 4) | ins[1]])
    raise ValueError(op)
