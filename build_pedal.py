#!/usr/bin/env python3
"""
HRT Performance Map Switch - MS43 430069, 3-slot map switch with PEDAL operation.

Builds on the verified map patch and adds:
  - state machine (hold brake 5 s -> tap throttle -> confirm with brake)
  - tacho needle feedback (method B, 1000/2000/3000 rpm)
  - slot index in RAM (starts at 0 automatically)

    python build_pedal.py original.bin pedal.bin

Correct the checksum afterwards (e.g. with the MS4x tool). Never flash an untested
file to a car - bench test with a recovery path (bootmode/BDM) is mandatory.

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
import sys
import asm166
import version

DIAG = '--diag' in sys.argv
DIAG2 = '--diag2' in sys.argv       # isolated needle hook: override returns a fixed 3333
DIAG3 = '--diag3' in sys.argv       # RAM test (EXTP) write + read back -> needle
DIAG3C = '--diag3c' in sys.argv     # RAM test PLAIN (no EXTP) 0x9E10 -> needle

CAL = 0x70000
# Patch code area 0x4C000-0x4DFFF (segment 0x0C). Deliberately NOT 0x4A8CC:
# the community patchlist injects there (DS2 logging, LC/RAL up to 0x4AC14) and
# custom CAN (OLM) lives at 0x4E000. 0x4C000-0x4E000 is free in all 069 versions
# and not used by any patchlist entry (v2.9.2).
CODE_FILE = 0x4C000
CODE_SEG = 0x0C
CODE_BASE_OFF = 0xC000            # (0x0CC000 & 0xFFFF)
CODE_END = 0x4E000                # end of the reserved area (exclusive)
STAMP_OFF = 0x2170                # 8-byte release stamp (version.stamp), cal page 0x1C

# --- Original maps + slot copies (as in the base patch) ---
SRC = {'n_min': (0x7CA7, 6), 'iga_pu': (0x7165, 24), 'iga_puc': (0x717D, 24),
       'iga_accin': (0x6CAD, 24)}   # iga_accin_puc: own descriptor like pu/puc
# Cal block from 0x1400 - ABOVE the community patchlist area (0x1316-0x1323:
# launch control / ignition cut hard limiter / rolling anti-lag). Free up to ~0x2FFC.
DST = {('n_min', 1): 0x1400, ('n_min', 2): 0x1408,
       ('iga_pu', 1): 0x1410, ('iga_pu', 2): 0x1428,
       ('iga_puc', 1): 0x1440, ('iga_puc', 2): 0x1458,
       ('iga_accin', 1): 0x2140, ('iga_accin', 2): 0x2158}  # 24 B, free >0x213C
DESC_FILE = 0x6F000
DESC_MEM = 0x7000
DESC = {('iga_pu', 1): 0x00, ('iga_pu', 2): 0x0C,
        ('iga_puc', 1): 0x18, ('iga_puc', 2): 0x24,
        ('iga_accin', 1): 0x30, ('iga_accin', 2): 0x3C}
DESC_LEN = 0x48                          # used DESC area (6 descriptors)
AXIS_X = (0x0F36, 0x1D)
AXIS_Y = (0x0480, 0x1D)
STOCK = {'iga_pu': 0x4830, 'iga_puc': 0x4848, 'iga_accin': 0x483C}

# --- Calibration parameters (page 0x1C), right after the copies ---
P = {'ARM': (0x1470, 2, 500),      # 5 s @ 10 ms
     'IDLETO': (0x1472, 2, 3000),  # 30 s
     'PEDHI': (0x1474, 2, 0xCCCC),  # ~80 %
     'PEDLO': (0x1476, 2, 0x199A),  # ~10 %
     'FBR0': (0x147A, 2, 1000),
     'FBR1': (0x147C, 2, 2000),
     'FBR2': (0x147E, 2, 3000)}

# --- VIN gate (legacy) ---
# The firmware code still contains the check routine so the generated code stays
# byte-identical to the in-car tested build. This open-source release always
# writes LOCK = 0x00 ("off"): the gate is permanently open, the file runs on any car.
VIN_KEYLEN = 32                          # reserved space for the key
VIN = {'LOCK':  (0x1F80, 1, 0x00),       # 0x00 = off
       'SRC':   (0x1F82, 2, 0x3C42),     # source offset in page 0 (UIF)
       'LEN':   (0x1F84, 2, 24),         # number of compared bytes (<= VIN_KEYLEN)
       'FBRPM': (0x1F86, 2, 500)}        # fixed needle value while blocked
VIN_KEY = 0x1F88                         # key bytes 0x1F88..0x1FA8

# --- RAM (page 2), operand = addr & 0x3FFF ---
# PLAIN addressing (no EXTP!), full logical addresses. Context DPPs:
#   DPP0=0x1C (cal 0x0xxx-0x3xxx -> 0x70000+), DPP2=2 (RAM 0x8xxx-0xBxxx),
#   DPP3=3 (RAM/SFR 0xCxxx-0xFxxx). Same addressing the firmware itself uses.
# RAM variables: base 0x9E10 - lower external RAM, verified readable/writable.
R_STAGE, R_STATE, R_DEB, R_FBACT = 0x9E10, 0x9E11, 0x9E12, 0x9E13
R_FBHOLD, R_PRESSED, R_SIG, R_TIMER, R_FBRPM = 0x9E14, 0x9E15, 0x9E16, 0x9E18, 0x9E1A
R_MILBL, R_BLKCNT = 0x9E1C, 0x9E1D       # MIL blink flag + counter
R_BRKREL = 0x9E1E                        # brake released since arming?
R_VINOK = 0x9E1F                         # VIN gate: 1=open, 0=blocked
SITE_EFE7 = 0x055474                     # MOVB [EFE7],RL4 in the CAN status builder
EFE7 = 0xEFE7                            # CAN status byte (DPP3)
P2, P3, PC = 2, 3, 0x1C            # (only for leftover diag code; EXTP is filtered out)
Q_FD2E = 0x17                      # m_FD2E (0xFD00 + 2*0x17 = 0xFD2E), bit addressable
PED = 0xE0FE                       # pedal (DPP3)
SPD = 0x847F                       # speed (DPP2)
RPM8 = 0x807F                      # rpm 8-bit (DPP2)
RPM16 = 0xE0E4                     # rpm 16-bit (DPP3)

# --- Call sites ---
SITE_PU = 0x2C998
SITE_PUC = 0x2C96C
SITE_ACCIN = 0x2C982              # MOV R12,#483C (iga_accin_puc descriptor)
SITE_NMIN12 = 0x437E2
SITE_NMIN13 = 0x437E6
SITE_CAN = 0x055498
TABLE_ENTRY = 0x6E492              # dispatcher far pointer of the pedal routine

# --- Additional maps (type B: MOV R12,#off; MOV R13,#page; CALLS lookup) ---
# name, xdf_addr, stock_off, stock_page, size(bytes), site, S1_off, S2_off
TYPEB = [
    ('ti1',   0xD9E4, 0x19E4, 0x1F, 384, 0x4440A, 0x1480, 0x1600),
    ('ti2',   0xDB64, 0x1B64, 0x1F, 384, 0x4444A, 0x1780, 0x1900),
    ('iga91', 0x71D5, 0x31D5, 0x1D, 320, 0x2C6E6, 0x1A80, 0x1BC0),
    ('iga98', 0x7315, 0x3315, 0x1D, 320, 0x2C6D8, 0x1D00, 0x1E40),
    # --- Cam targets on overrun (immediate pointer, pg1D, 6x6=36 B). Cal slots
    #     above the VIN block (0x2000+), 36 B each, contiguous up to 0x2120.
    ('camtco1ex', 0x6090, 0x2090, 0x1D, 36, 0x33A08, 0x2000, 0x2024),
    ('camtco1in', 0x6184, 0x2184, 0x1D, 36, 0x339DC, 0x2048, 0x206C),
    ('camtco2ex', 0x6278, 0x2278, 0x1D, 36, 0x339F8, 0x2090, 0x20B4),
    ('camtco2in', 0x636C, 0x236C, 0x1D, 36, 0x339CC, 0x20D8, 0x20FC),
    # Overrun minimum rpm with A/C on (immediate, pg1D, 6x1). Cal slots after the
    # constant slot tables (0x2130+), 6 B each.
    ('nminaccin', 0x7C9B, 0x3C9B, 0x1D, 6, 0x43802, 0x2130, 0x2136),
]

ORIG = {SITE_PU: bytes.fromhex('e6fc3048'),
        SITE_PUC: bytes.fromhex('e6fc4848'),
        SITE_ACCIN: bytes.fromhex('e6fc3c48'),
        SITE_NMIN12: bytes.fromhex('e6fca73c'),
        SITE_NMIN13: bytes.fromhex('e6fd1d00'),
        SITE_CAN: bytes.fromhex('f2fce4e0'),
        SITE_EFE7: bytes.fromhex('f7f8e7ef')}
_TYPEB_ORIG = {'ti1': 'e6fce419e6fd1f00', 'ti2': 'e6fc641be6fd1f00',
               'iga91': 'e6fcd531e6fd1d00', 'iga98': 'e6fc1533e6fd1d00',
               'camtco1ex': 'e6fc9020e6fd1d00', 'camtco1in': 'e6fc8421e6fd1d00',
               'camtco2ex': 'e6fc7822e6fd1d00', 'camtco2in': 'e6fc6c23e6fd1d00',
               'nminaccin': 'e6fc9b3ce6fd1d00'}

# --- Constant switch (read redirect to a RAM shadow) -------------------------
# The firmware read site reads the RAM shadow (0x9E2x, DPP2) instead of the cal
# constant. upd_const fills the shadow every cycle from the cal slot table
# (DPP0=0x1C) for the active slot. Slot 0 = stock (all slots preset with the
# stock value). c_n_max_hys/hys_max are the same constants the X001 build
# switches by redirect; c_t_puc_deacc_vs is new.
R_C_HYS, R_C_HYSMAX, R_C_DEACCVS = 0x9E20, 0x9E21, 0x9E22   # RAM shadows (DPP2)
CT_HYS, CT_HYSMAX, CT_DEACCVS = 0x2120, 0x2124, 0x2128      # cal slot tables
CONST_END = 0x212E                                          # first free byte
# name, cal_addr, bits, [read sites], shadow_ram, cal_table
CONSTS = [
    ('c_n_max_hys',     0x0BFD,  8, [0x302B4, 0x58CC6], R_C_HYS,     CT_HYS),
    ('c_n_max_hys_max', 0x0BFF,  8, [0x58CD8],          R_C_HYSMAX,  CT_HYSMAX),
    ('c_t_puc_deacc_vs', 0x08F2, 16, [0x2D7C2],         R_C_DEACCVS, CT_DEACCVS),
]


def getter_desc(name):
    """Descriptor getter: R12 = descriptor of the active slot (0 = stock)."""
    s1, s2 = DESC_MEM + DESC[(name, 1)], DESC_MEM + DESC[(name, 2)]
    pr = [('label', 'g_' + name), ('PUSHPSW',)]
    pr += [('EXTP', P2), ('MOVBRM', 4, R_STAGE)]
    pr += [('MOVWRI', 12, STOCK[name]),
           ('CMPBRI', 4, 1), ('JMPR', 'NZ', 'g_%s_1' % name),
           ('MOVWRI', 12, s1), ('label', 'g_%s_1' % name),
           ('CMPBRI', 4, 2), ('JMPR', 'NZ', 'g_%s_2' % name),
           ('MOVWRI', 12, s2), ('label', 'g_%s_2' % name),
           ('POPPSW',), ('RETS',)]
    return pr


def program():
    pr = []
    # ms_task is called from the CAN send routine (mil_helper) - that also runs
    # with the engine OFF. No pedal task trampoline any more.

    # state machine
    pr += [('label', 'ms_task'),
           ('PUSHR', 4), ('PUSHR', 5), ('PUSHPSW',)]
    if DIAG:
        # Diagnostics: needle shows input signals (ignition on, engine off)
        #   1000 = running/no brake | 2000 = BLS | 3000 = BTS | 4000 = both
        pr += [('EXTP', P2), ('MOVWRM', 4, R_SIG),
               ('CMPWRI', 4, 0xA55A), ('JMPR', 'Z', 'd_sig_ok'),
               ('MOVWRI', 4, 0xA55A), ('EXTP', P2), ('MOVWMR', 4, R_SIG),
               ('label', 'd_sig_ok'),
               ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
               ('MOVWRI', 5, 1000),
               ('JNB', Q_FD2E, 3, 'd_bls0'),
               ('JNB', Q_FD2E, 4, 'd_only_bls'),
               ('MOVWRI', 5, 4000), ('JMPR', 'UC', 'd_store'),
               ('label', 'd_only_bls'), ('MOVWRI', 5, 2000), ('JMPR', 'UC', 'd_store'),
               ('label', 'd_bls0'),
               ('JNB', Q_FD2E, 4, 'd_store'),
               ('MOVWRI', 5, 3000),
               ('label', 'd_store'),
               ('EXTP', P2), ('MOVWMR', 5, R_FBRPM),
               ('POPPSW',), ('POPR', 5), ('POPR', 4), ('RETS',)]
    pr += [# signature init
           ('EXTP', P2), ('MOVWRM', 4, R_SIG),
           ('CMPWRI', 4, 0xA55A), ('JMPR', 'Z', 'mt_inited'),
           ('MOVBRI', 4, 0),
           ('EXTP', P2), ('MOVBMR', 4, R_STAGE),
           ('EXTP', P2), ('MOVBMR', 4, R_STATE),
           ('EXTP', P2), ('MOVBMR', 4, R_DEB),
           ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
           ('EXTP', P2), ('MOVBMR', 4, R_FBHOLD),
           ('EXTP', P2), ('MOVBMR', 4, R_PRESSED),
           ('EXTP', P2), ('MOVBMR', 4, R_MILBL),
           ('EXTP', P2), ('MOVBMR', 4, R_BLKCNT),
           ('EXTP', P2), ('MOVBMR', 4, R_BRKREL),
           ('MOVWRI', 4, 0), ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('MOVWRI', 4, 0xA55A), ('EXTP', P2), ('MOVWMR', 4, R_SIG),
           ('CALLSL', CODE_SEG, 'vin_check'),   # check the VIN gate once
           ('label', 'mt_inited'),
           # --- VIN gate (every cycle; always open in this release) ---
           # If blocked: force slot 0 (stock), hold the needle at a fixed value
           # when stopped with the engine off, skip the rest of the state machine.
           ('EXTP', P2), ('MOVBRM', 4, R_VINOK),
           ('CMPBRI', 4, 1), ('JMPR', 'Z', 'mt_vin_ok'),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_STAGE),
           ('EXTP', P2), ('MOVBRM', 4, SPD),
           ('CMPBRI', 4, 0), ('JMPA', 'NZ', 'mt_done'),
           ('EXTP', P2), ('MOVBRM', 4, RPM8),
           ('CMPBRI', 4, 2), ('JMPA', 'NC', 'mt_done'),
           ('EXTP', PC), ('MOVWRM', 5, VIN['FBRPM'][0]),
           ('EXTP', P2), ('MOVWMR', 5, R_FBRPM),
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
           ('JMPA', 'UC', 'mt_done'),
           ('label', 'mt_vin_ok'),
           # count down the feedback hold
           ('EXTP', P2), ('MOVBRM', 4, R_FBHOLD),
           ('CMPBRI', 4, 0), ('JMPR', 'Z', 'mt_nofb'),
           ('SUBBS', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_FBHOLD),
           ('CMPBRI', 4, 0), ('JMPR', 'NZ', 'mt_nofb'),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
           ('label', 'mt_nofb'),
           # context: vehicle stopped + engine off
           ('EXTP', P2), ('MOVBRM', 4, SPD),
           ('CMPBRI', 4, 0), ('JMPA', 'NZ', 'mt_reset'),
           ('EXTP', P2), ('MOVBRM', 4, RPM8),
           ('CMPBRI', 4, 2), ('JMPA', 'NC', 'mt_reset'),
           # state dispatch
           ('EXTP', P2), ('MOVBRM', 4, R_STATE),
           ('CMPBRI', 4, 1), ('JMPA', 'Z', 'mt_adjust'),
           # --- IDLE --- (MIL off, needle display off)
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_MILBL),
           ('EXTP', P2), ('MOVBMR', 4, R_BLKCNT),
           ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
           ('JNB', Q_FD2E, 3, 'mt_idle_rel'),
           ('JNB', Q_FD2E, 4, 'mt_idle_rel'),
           ('EXTP', P2), ('MOVWRM', 4, R_TIMER),
           ('ADDS', 4, 1), ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('EXTP', PC), ('MOVWRM', 5, P['ARM'][0]),
           ('CMPWRR', 4, 5), ('JMPA', 'C', 'mt_done'),
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_STATE),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_BRKREL),  # not released yet
           ('EXTP', PC), ('MOVWRM', 4, P['IDLETO'][0]),
           ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_DEB),
           ('CALLSL', CODE_SEG, 'show_stage'),
           ('JMPA', 'UC', 'mt_done'),
           ('label', 'mt_idle_rel'),
           ('MOVWRI', 4, 0), ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('JMPA', 'UC', 'mt_done'),
           # --- ADJUST ---
           ('label', 'mt_adjust'),
           ('CALLSL', CODE_SEG, 'show_stage'),   # keep the needle on the slot
           ('EXTP', P2), ('MOVWRM', 4, R_TIMER),
           ('SUBS', 4, 1), ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('CMPWRI', 4, 0), ('JMPR', 'NZ', 'mt_adj_cont'),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_STATE),
           ('JMPA', 'UC', 'mt_done'),
           ('label', 'mt_adj_cont'),
           ('JNB', Q_FD2E, 3, 'mt_adj_nobrake'),
           # Brake pressed: only count it as confirmation if it has been released
           # at least once since arming (otherwise it is still the hold press
           # used for arming).
           ('EXTP', P2), ('MOVBRM', 4, R_BRKREL),
           ('CMPBRI', 4, 0), ('JMPA', 'Z', 'mt_done'),
           ('EXTP', P2), ('MOVBRM', 4, R_DEB), ('ADDBS', 4, 1),
           ('EXTP', P2), ('MOVBMR', 4, R_DEB),
           ('CMPBRI', 4, 5), ('JMPA', 'C', 'mt_done'),
           ('CALLSL', CODE_SEG, 'show_stage'),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_STATE),
           ('MOVWRI', 4, 0), ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('JMPA', 'UC', 'mt_done'),
           ('label', 'mt_adj_nobrake'),
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_BRKREL),  # release seen
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_DEB),
           ('EXTP', P3), ('MOVWRM', 4, PED),
           ('EXTP', PC), ('MOVWRM', 5, P['PEDHI'][0]),
           ('CMPWRR', 4, 5), ('JMPR', 'C', 'mt_check_lo'),
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_PRESSED),
           ('JMPA', 'UC', 'mt_done'),
           ('label', 'mt_check_lo'),
           ('EXTP', P2), ('MOVBRM', 4, R_PRESSED),
           ('CMPBRI', 4, 0), ('JMPA', 'Z', 'mt_done'),
           ('EXTP', P3), ('MOVWRM', 4, PED),
           ('EXTP', PC), ('MOVWRM', 5, P['PEDLO'][0]),
           ('CMPWRR', 4, 5), ('JMPA', 'NC', 'mt_done'),
           ('EXTP', P2), ('MOVBRM', 4, R_STAGE), ('ADDBS', 4, 1),
           ('CMPBRI', 4, 3), ('JMPR', 'NZ', 'mt_st_ok'), ('MOVBRI', 4, 0),
           ('label', 'mt_st_ok'),
           ('EXTP', P2), ('MOVBMR', 4, R_STAGE),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_PRESSED),
           ('EXTP', PC), ('MOVWRM', 4, P['IDLETO'][0]),
           ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('CALLSL', CODE_SEG, 'show_stage'),
           ('JMPA', 'UC', 'mt_done'),
           # --- RESET ---
           ('label', 'mt_reset'),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_STATE),
           ('EXTP', P2), ('MOVBMR', 4, R_DEB),
           ('EXTP', P2), ('MOVBMR', 4, R_MILBL),
           ('EXTP', P2), ('MOVBMR', 4, R_BLKCNT),
           ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
           ('MOVWRI', 4, 0), ('EXTP', P2), ('MOVWMR', 4, R_TIMER),
           ('label', 'mt_done'),
           ('CALLSL', CODE_SEG, 'upd_const'),   # fill constant shadows for the slot
           ('POPPSW',), ('POPR', 5), ('POPR', 4), ('RETS',)]

    # upd_const: shadow[const] = cal_table[const][stage]. R4=stage, R5=value.
    pr += [('label', 'upd_const'),
           ('PUSHPSW',), ('PUSHR', 4), ('PUSHR', 5),
           ('EXTP', P2), ('MOVBRM', 4, R_STAGE)]
    for nm, caddr, bits, sites, shadow, ctab in CONSTS:
        tag = nm.replace('c_', '').replace('__', '_')
        if bits == 8:
            pr += [('EXTP', PC), ('MOVBRM', 5, ctab),
                   ('CMPBRI', 4, 1), ('JMPR', 'NZ', 'uc_%s_1' % tag),
                   ('EXTP', PC), ('MOVBRM', 5, ctab + 1),
                   ('label', 'uc_%s_1' % tag),
                   ('CMPBRI', 4, 2), ('JMPR', 'NZ', 'uc_%s_2' % tag),
                   ('EXTP', PC), ('MOVBRM', 5, ctab + 2),
                   ('label', 'uc_%s_2' % tag),
                   ('EXTP', P2), ('MOVBMR', 5, shadow)]
        else:  # 16 bit
            pr += [('EXTP', PC), ('MOVWRM', 5, ctab),
                   ('CMPBRI', 4, 1), ('JMPR', 'NZ', 'uc_%s_1' % tag),
                   ('EXTP', PC), ('MOVWRM', 5, ctab + 2),
                   ('label', 'uc_%s_1' % tag),
                   ('CMPBRI', 4, 2), ('JMPR', 'NZ', 'uc_%s_2' % tag),
                   ('EXTP', PC), ('MOVWRM', 5, ctab + 4),
                   ('label', 'uc_%s_2' % tag),
                   ('EXTP', P2), ('MOVWMR', 5, shadow)]
    pr += [('POPR', 5), ('POPR', 4), ('POPPSW',), ('RETS',)]

    # show_stage: set the needle feedback
    pr += [('label', 'show_stage'),
           ('PUSHPSW',), ('EXTP', P2), ('MOVBRM', 4, R_STAGE),
           ('CMPBRI', 4, 1), ('JMPR', 'Z', 'ss_1'),
           ('CMPBRI', 4, 2), ('JMPR', 'Z', 'ss_2'),
           ('EXTP', PC), ('MOVWRM', 5, P['FBR0'][0]), ('JMPR', 'UC', 'ss_set'),
           ('label', 'ss_1'),
           ('EXTP', PC), ('MOVWRM', 5, P['FBR1'][0]), ('JMPR', 'UC', 'ss_set'),
           ('label', 'ss_2'),
           ('EXTP', PC), ('MOVWRM', 5, P['FBR2'][0]),
           ('label', 'ss_set'),
           ('EXTP', P2), ('MOVWMR', 5, R_FBRPM),
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_FBACT),
           ('MOVBRI', 4, 100), ('EXTP', P2), ('MOVBMR', 4, R_FBHOLD),
           ('POPPSW',), ('RETS',)]

    # vin_check (legacy): compares the UIF fingerprint against the stored key.
    # Sets R_VINOK (1=open, 0=blocked). LOCK byte 0x00 -> open (always the case in
    # this release). The UIF (page 0) is read via EXTP0 - the firmware's own method.
    pr += [('label', 'vin_check'),
           ('PUSHPSW',), ('PUSHR', 6), ('PUSHR', 7), ('PUSHR', 9),
           ('EXTP', PC), ('MOVBRM', 4, VIN['LOCK'][0]),
           ('CMPBRI', 4, 0x5A), ('JMPR', 'Z', 'vc_dolock'),
           # lock off -> open
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_VINOK),
           ('JMPR', 'UC', 'vc_end'),
           ('label', 'vc_dolock'),
           ('EXTP', PC), ('MOVWRM', 6, VIN['SRC'][0]),   # R6 = UIF offset (value)
           ('MOVWRI', 7, VIN_KEY),                        # R7 = key pointer
           ('EXTP', PC), ('MOVWRM', 9, VIN['LEN'][0]),    # R9 = counter
           ('label', 'vc_loop'),
           ('EXTP0',), ('MOVBRIND', 4, 6),   # RL4 = UIF[R6] (page 0)
           ('MOVBRIND', 5, 7),               # RL5 = key[R7] (DPP0 cal)
           ('CMPBRR', 4, 5), ('JMPR', 'NZ', 'vc_fail'),
           ('ADDS', 6, 1), ('ADDS', 7, 1), ('SUBS', 9, 1),
           ('JMPR', 'NZ', 'vc_loop'),
           ('MOVBRI', 4, 1), ('EXTP', P2), ('MOVBMR', 4, R_VINOK),
           ('JMPR', 'UC', 'vc_end'),
           ('label', 'vc_fail'),
           ('MOVBRI', 4, 0), ('EXTP', P2), ('MOVBMR', 4, R_VINOK),
           ('label', 'vc_end'),
           ('POPR', 9), ('POPR', 7), ('POPR', 6), ('POPPSW',), ('RETS',)]

    # rpm override (replaces MOV R12,[E0E4])
    if DIAG3C:
        # PLAIN access (no EXTP), full address 0x9E10 (DPP2=2 in this context).
        pr += [('label', 'rpm_override'),
               ('PUSHPSW',),
               ('MOVWRI', 12, 2345),
               ('MOVWMR', 12, 0x9E10),    # [9E10] = 2345  (DPP2 relative)
               ('MOVWRI', 12, 0),
               ('MOVWRM', 12, 0x9E10),    # R12 = [9E10]
               ('POPPSW',), ('RETS',)]
    elif DIAG3:
        # RAM test: write 2345 to R_STAGE, read it back -> needle.
        #   needle ~2345    -> usable RAM
        #   needle 0/garbage -> address not usable
        pr += [('label', 'rpm_override'),
               ('PUSHPSW',),
               ('MOVWRI', 12, 2345),
               ('EXTP', P2), ('MOVWMR', 12, R_STAGE),   # write
               ('MOVWRI', 12, 0),
               ('EXTP', P2), ('MOVWRM', 12, R_STAGE),   # read back
               ('POPPSW',), ('RETS',)]
    elif DIAG2:
        # isolation test: unconditionally return 3333 (without ms_task).
        pr += [('label', 'rpm_override'),
               ('PUSHPSW',), ('MOVWRI', 12, 3333), ('POPPSW',), ('RETS',)]
    else:
        # only with a valid signature AND fbact, otherwise the real rpm.
        pr += [('label', 'rpm_override'),
               ('PUSHPSW',),
               ('EXTP', P2), ('MOVWRM', 4, R_SIG),
               ('CMPWRI', 4, 0xA55A), ('JMPR', 'NZ', 'ov_real'),
               ('EXTP', P2), ('MOVBRM', 4, R_FBACT),
               ('CMPBRI', 4, 0), ('JMPR', 'Z', 'ov_real'),
               ('EXTP', P2), ('MOVWRM', 12, R_FBRPM), ('JMPR', 'UC', 'ov_end'),
               ('label', 'ov_real'),
               ('EXTP', P3), ('MOVWRM', 12, RPM16),
               ('label', 'ov_end'),
               ('POPPSW',), ('RETS',)]

    # CAN hook (replaces MOVB [EFE7],RL4): drives ms_task (so it also runs with
    # the engine off) and writes the status byte back unchanged. (MIL removed.)
    if DIAG2 or DIAG3 or DIAG3C:
        pr += [('label', 'mil_helper'),
               ('PUSHPSW',), ('MOVBMR', 4, 0xEFE7),
               ('POPPSW',), ('RETS',)]
    else:
        pr += [('label', 'mil_helper'),
               ('PUSHPSW',),
               ('CALLSL', CODE_SEG, 'ms_task'),       # drive the state machine
               ('MOVBMR', 4, EFE7),                   # status byte unchanged
               ('POPPSW',), ('RETS',)]

    # getters
    pr += getter_desc('iga_pu')
    pr += getter_desc('iga_puc')
    pr += getter_desc('iga_accin')
    load = [('EXTP', P2), ('MOVBRM', 4, R_STAGE)]
    pr += [('label', 'g_nmin'), ('PUSHPSW',)] + load
    pr += [('MOVWRI', 12, 0x3CA7), ('MOVWRI', 13, 0x1D),
           ('CMPBRI', 4, 1), ('JMPR', 'NZ', 'gn_1'),
           ('MOVWRI', 12, DST[('n_min', 1)]), ('MOVWRI', 13, 0x1C),
           ('label', 'gn_1'),
           ('CMPBRI', 4, 2), ('JMPR', 'NZ', 'gn_2'),
           ('MOVWRI', 12, DST[('n_min', 2)]), ('MOVWRI', 13, 0x1C),
           ('label', 'gn_2'),
           ('POPPSW',), ('RETS',)]
    # type B getters (R12=off, R13=page per slot) - R4 is saved
    for nm, xa, soff, spage, sz, site, s1, s2 in TYPEB:
        pr += [('label', 'g_' + nm), ('PUSHPSW',), ('PUSHR', 4)] + load
        pr += [('MOVWRI', 12, soff), ('MOVWRI', 13, spage),
               ('CMPBRI', 4, 1), ('JMPR', 'NZ', 'gb_%s_1' % nm),
               ('MOVWRI', 12, s1), ('MOVWRI', 13, 0x1C),
               ('label', 'gb_%s_1' % nm),
               ('CMPBRI', 4, 2), ('JMPR', 'NZ', 'gb_%s_2' % nm),
               ('MOVWRI', 12, s2), ('MOVWRI', 13, 0x1C),
               ('label', 'gb_%s_2' % nm),
               ('POPR', 4), ('POPPSW',), ('RETS',)]
    # Remove all EXTP: plain DPP addressing (like the firmware). The operands are
    # full logical addresses that resolve correctly through DPP0=1C/DPP2=2/DPP3=3.
    # EXTP did NOT override -> accesses wrongly went to DPP0 = cal flash.
    pr = [x for x in pr if x[0] != 'EXTP']
    return pr


def u16(v):
    return bytes([v & 0xFF, (v >> 8) & 0xFF])


def check_base(d):
    """Checks whether d is a patchable stock MS430069 bin.
    Returns (ok, reason) - without changing anything."""
    if len(d) != 0x80000:
        return False, 'Not a 512 KiB file (%d bytes)' % len(d)
    for off, exp in ORIG.items():
        if bytes(d[off:off + len(exp)]) != exp:
            return False, ('Hook site %05X does not match (not a stock MS430069 '
                           'or already patched with a map switch)' % off)
    for nm, xa, soff, spage, sz, site, s1, s2 in TYPEB:
        if bytes(d[site:site + 8]) != bytes.fromhex(_TYPEB_ORIG[nm]):
            return False, 'Hook site %05X (%s) does not match' % (site, nm)
    return True, 'Stock MS430069 bin detected'


def patch(d, slot_src=None):
    """Patches d (bytearray, 512 KiB) in place with the map switch.
    Returns (log, info). Raises ValueError on validation/collision errors.

    slot_src: optional slot sources {stage: bytes}, stage 1 -> slot 2, stage 2 ->
    slot 3. Every source must be the same firmware (same offsets); only the
    switched maps/constants are read, the rest is not touched."""
    ok, reason = check_base(d)
    if not ok:
        raise ValueError(reason)
    slot_src = dict(slot_src or {})
    for st, src in slot_src.items():
        oks, rs = check_base(src)
        if not oks:
            raise ValueError('Slot %d source does not match: %s' % (st + 1, rs))
    log = []
    info = {}
    log.append('%d original sites verified' % (len(ORIG) + len(TYPEB)))

    # check free space (desc + cal start + iga_accin copies; code after assembling)
    for o, n, w in [(DESC_FILE, DESC_LEN, 'Desc'), (CAL + 0x1400, 0x80, 'Cal'),
                    (CAL + 0x2140, 0x30, 'Cal-iga_accin'),
                    (CAL + STAMP_OFF, version.STAMP_LEN, 'Release stamp')]:
        if set(d[o:o + n]) != {0xFF}:
            raise ValueError('Target area %s @%05X not empty (collision?)'
                             % (w, o))
    log.append('Target areas empty')

    # map copies: slot from its own slot bin, otherwise from the host bin.
    for name, (sa, n) in SRC.items():
        for st in (1, 2):
            da = DST[(name, st)]
            base = slot_src.get(st, d)
            d[CAL + da:CAL + da + n] = base[CAL + sa:CAL + sa + n]
    log.append('%d map copies (%d from slot sources)'
               % (len(SRC) * 2, len(SRC) * len(slot_src)))

    # descriptors
    for (name, st), rel in DESC.items():
        da = DST[(name, st)]
        desc = (u16(da) + u16(0x1C) + u16(AXIS_X[0]) + u16(AXIS_X[1])
                + u16(AXIS_Y[0]) + u16(AXIS_Y[1]))
        d[DESC_FILE + rel:DESC_FILE + rel + 12] = desc
    log.append('%d descriptors' % len(DESC))

    # calibration parameters
    for nm, (off, sz, val) in P.items():
        d[CAL + off:CAL + off + 2] = u16(val)
    log.append('Calibration parameters (ARM=500 -> 5 s, etc.)')

    # type B map copies (main fuel + ignition)
    tb_end = max(s2 + sz for _, _, _, _, sz, _, _, s2 in TYPEB)
    if set(d[CAL + 0x1480:CAL + tb_end]) - {0xFF}:
        raise ValueError('Cal area for additional maps not empty')
    for nm, xa, soff, spage, sz, site, s1, s2 in TYPEB:
        for st, dst in ((1, s1), (2, s2)):
            base = slot_src.get(st, d)
            d[CAL + dst:CAL + dst + sz] = base[CAL + xa:CAL + xa + sz]
    log.append('%d additional map copies (stock values) up to %04X'
               % (len(TYPEB) * 2, tb_end))

    # constants: cal slot tables (all slots = stock) + redirect the read sites
    if set(d[CAL + CT_HYS:CAL + CONST_END]) - {0xFF}:
        raise ValueError('Cal area for constant slot tables not empty')
    for nm, caddr, bits, sites, shadow, ctab in CONSTS:
        nb = bits // 8
        for k in range(3):                       # slot 0 = host, 1/2 from slot bin
            base = d if k == 0 else slot_src.get(k, d)
            stock = bytes(base[CAL + caddr:CAL + caddr + nb])
            d[CAL + ctab + k * nb:CAL + ctab + k * nb + nb] = stock
        for s in sites:
            if bytes(d[s + 2:s + 4]) != u16(caddr):
                raise ValueError('Const read site %05X (%s): operand %s != %04X '
                                 '(different software version?)'
                                 % (s, nm, bytes(d[s + 2:s + 4]).hex(), caddr))
            d[s + 2:s + 4] = u16(shadow)
    log.append('%d constants switched via read redirect' % len(CONSTS))

    # VIN block: always "lock off" (0x00), the gate stays open
    vin_end = VIN_KEY + VIN_KEYLEN
    if set(d[CAL + VIN['LOCK'][0]:CAL + vin_end]) - {0xFF}:
        raise ValueError('Cal area for the VIN block not empty')
    d[CAL + VIN['LOCK'][0]] = 0x00
    log.append('No VIN lock, runs on any car')
    for nm in ('SRC', 'LEN', 'FBRPM'):
        off, sz, val = VIN[nm]
        d[CAL + off:CAL + off + 2] = u16(val)

    # assemble the code
    code, labels = asm166.assemble(program(), CODE_BASE_OFF)
    if CODE_FILE + len(code) > CODE_END:
        raise ValueError('Code too large for the free flash area')
    if set(d[CODE_FILE:CODE_FILE + len(code)]) != {0xFF}:
        raise ValueError('Code area %05X-%05X not empty '
                         '(collision with an existing patch?)'
                         % (CODE_FILE, CODE_FILE + len(code) - 1))
    d[CODE_FILE:CODE_FILE + len(code)] = code
    log.append('Code assembled: %d bytes @ %05X' % (len(code), CODE_FILE))

    # hooks
    def callseg(lab):
        return bytes([0xDA, CODE_SEG]) + u16(labels[lab])
    d[SITE_PU:SITE_PU + 4] = callseg('g_iga_pu')
    d[SITE_PUC:SITE_PUC + 4] = callseg('g_iga_puc')
    d[SITE_ACCIN:SITE_ACCIN + 4] = callseg('g_iga_accin')
    d[SITE_NMIN12:SITE_NMIN12 + 4] = callseg('g_nmin')
    d[SITE_NMIN13:SITE_NMIN13 + 4] = bytes([0xCC, 0x00, 0xCC, 0x00])  # 2x NOP
    d[SITE_CAN:SITE_CAN + 4] = callseg('rpm_override')
    d[SITE_EFE7:SITE_EFE7 + 4] = callseg('mil_helper')
    for nm, xa, soff, spage, sz, site, s1, s2 in TYPEB:
        d[site:site + 4] = callseg('g_' + nm)
        d[site + 4:site + 8] = bytes([0xCC, 0x00, 0xCC, 0x00])
    log.append('%d hooks written (incl. %d additional maps)'
               % (6 + len(TYPEB), len(TYPEB)))
    d[CAL + STAMP_OFF:CAL + STAMP_OFF + version.STAMP_LEN] = version.stamp('ms430069')
    info['release'] = version.TAG
    log.append('Release stamp %s @%05X' % (version.TAG, CAL + STAMP_OFF))
    return log, info


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if len(args) != 2:
        print(__doc__)
        sys.exit(1)
    inp, outp = args
    d = bytearray(open(inp, 'rb').read())
    try:
        log, info = patch(d)
    except ValueError as e:
        sys.exit('ERROR: %s' % e)
    open(outp, 'wb').write(bytes(d))
    print('--- Pedal patch OK: %s' % outp)
    for l in log:
        print('   ' + l)
    print('   ms_task runs from the CAN send routine (also with the engine off)')
    print('\nCorrect the checksum (e.g. MS4x tool). Bench test with recovery is mandatory.')


if __name__ == '__main__':
    main()
