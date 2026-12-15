#!/usr/bin/env python3
"""
HRT Performance Map Switch - MS43X001 custom firmware, LIVE map switch (R1.2).

Like the MS43X pedal switch, but switched WHILE DRIVING with the cruise control
"+" button on the steering wheel (with cruise control OFF), with a menu and
tacho needle feedback. Same map/constant set as the pedal build (18 maps +
24 constants, R1.2 NLS per slot). Adapted to the MS43X addresses; own switching
state in RAM (0x9E2A-0x9E33).
  - buttons via the decoded MFL state [0x80B6] ("+"=2, "-"=3)
  - cruise gate 0xFD18/0x02 (menu only with cruise control off)
  - applied when lifting off the throttle (pedal < PEDLIFT), no load step
  - code in free flash 0x4B544 (seg 4), cal block 0x71400 (page 0x1C)
  - CAN drive 0x55474 + needle override 0x55498
  - MIL stays dormant (MILMASK=0x00); the needle is the feedback.

Own product stamp 'L' (version.stamp('ms43xlive')) so the live switch can be
told apart from the pedal switch (otherwise both 'X'/R1.2).

    python build_ms43x_live.py original.bin out.bin

Correct the checksum afterwards (e.g. with the MS4x tool). Never flash an untested
file to a car - bench test with a recovery path (bootmode/BDM) is mandatory.

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
import sys
import asm166
import version

RAMTEST = '--ramtest' in sys.argv    # diagnostics: write/read 2345 at 0x9E10 -> needle
# Pedal diagnostics: needle shows [addr]>>4. Default 0xE0FE; --pedtest=0xXXXX for others.
PEDTEST = None
for _a in sys.argv:
    if _a == '--pedtest':
        PEDTEST = 0xE0FE
    elif _a.startswith('--pedtest='):
        PEDTEST = int(_a.split('=', 1)[1], 16)
DECTEST = '--dectest' in sys.argv   # needle = decoder [0x80B6]: "+"(2)->3000, "-"(3)->1500
HBTEST = '--hbtest' in sys.argv     # heartbeat: does EFE7 hook->mil_helper->code fire? needle->2500
PROBEHC = '--probehc' in sys.argv   # full build; needle shows menu state (1000=ms_task never runs,
                                    #   500=idle, 2000="+" counter running, 4000=menu open)

CAL = 0x70000
CODE_FILE = 0x4B544          # free flash (19 KB), segment 4
CODE_SEG = 0x04
CODE_BASE_OFF = 0xB544       # 0x4B544 & 0xFFFF
CAL_PAGE = 0x1C              # page of the cal block (0x70000)

# --- RAM (plain DPP addressing, verified on 430069) ---
R_STAGE, R_STATE, R_DEB, R_FBACT = 0x9E10, 0x9E11, 0x9E12, 0x9E13
R_FBHOLD, R_PRESSED, R_SIG, R_TIMER, R_FBRPM = 0x9E14, 0x9E15, 0x9E16, 0x9E18, 0x9E1A
R_BRKREL = 0x9E1E
R_VINOK = 0x9E1F
R_HYS, R_HYSMAX = 0x9E20, 0x9E21    # shadows of the rev limiter constants
R_LCIGA98, R_LCIGAE85 = 0x9E22, 0x9E23    # shadow launch ignition offset RON98/E85
R_RALIGA98, R_RALIGAE85 = 0x9E24, 0x9E25  # shadow RAL ignition offset RON98/E85
R_CONFLC = 0x9E26                         # shadow LC config
R_LCAF98, R_LCAFE85 = 0x9E27, 0x9E28      # shadow LC AFR target RON98/E85
R_LCNMAX = 0x9E29                         # shadow LC rpm limit
# --- Live switching ---
R_PENDING = 0x9E2A    # requested slot (waits for throttle lift)
R_PENDREQ = 0x9E2B    # 1 = slot change requested
R_MFLPREV = 0x9E2C    # MFL button bits from the last cycle (edge detection)
R_BLINK = 0x9E2D      # MIL blink counter
R_MENU = 0x9E2E       # 0 = menu closed, 1 = menu open
R_HOLDCNT = 0x9E2F    # cycles "+" held (menu open detection)
R_MENUTO = 0x9E30     # inactivity timeout in the menu (word, cycles)
R_DNCNT = 0x9E32      # cycles "-" held in the menu (tap vs. hold/RAL)
# 0x9E33 = MFL (synthetic button byte, see below)
# R1.2: shadows conf_nls + 7 NLS parameters per slot. Free RAM from 0x9E34 - 0x9E2A-0x9E33
# are used by the switching state in the live build (unlike the pedal build, NLS at 0x9E2A+).
R_CONFNLS = 0x9E34                                   # shadow no-lift-shift config
R_NLSVSMIN, R_NLSPVSMIN, R_NLSACTNMAX = 0x9E35, 0x9E36, 0x9E37
R_NLSIGAE85, R_NLSIGA98 = 0x9E38, 0x9E39
R_NLSAFE85, R_NLSAF98 = 0x9E3A, 0x9E3B
# (0x9E3C..0x9E77 free/unused)
R_OBTHR98, R_OBTHRHYS98 = 0x9E78, 0x9E79  # shadow overboost threshold + hysteresis RON98
R_SCR98, R_SCRE85 = 0x9E7A, 0x9E7B        # shadow scramble boost offset RON98/E85
R_OBTHRE85, R_OBTHRHYSE85 = 0x9E7C, 0x9E7D # shadow overboost threshold + hysteresis E85

# --- CAN / signal sites (identical to 430069) ---
SITE_EFE7 = 0x055474         # MOVB [EFE7],RL4 -> drives ms_task
SITE_CAN = 0x055498          # MOV R12,[E0E4]  -> needle/rpm override
EFE7 = 0xEFE7
Q_FD2E = 0x17                # brake light bits m_FD2E.3/.4
PED = 0xE0FE
SPD = 0x847F
RPM8 = 0x807F
RPM16 = 0xE0E4
# --- MFL / steering wheel cruise buttons (live trigger) ---
# Buttons via the DECODED state [0x80B6] (raw bits are unreliable between cars;
# confirmed in the car 26.10.2026: "+"->state 2, "-"->state 3). ms_task builds a
# synthetic button byte in [MFL] from it, which the state machine reads by bit mask.
MFL_DEC = 0x80B6      # decoded MFL state (1=active,2="+",3="-",4="+"held,5=set,6="-"held,7=idle)
MFL = 0x9E33          # R_SMFL: synthetic button byte built from MFL_DEC (0x9E33 was free)
MFL_UP = 0x08         # "+" in the synthetic byte
MFL_DN = 0x02         # "-" in the synthetic byte
# Cruise on/off gate: switching only with cruise control OFF so the buttons (which
# are also used for LC/RAL by holding, and for cruise control itself) don't collide.
# Cruise status: the I/O button toggles bit 0x02 in WORD 0xFD18 in the decoder
# (@0x9B530) (= cruise on/off). An earlier guess 0xFD19 was the high byte of this
# word and did not react. Gate: menu only with cruise OFF (the menu opens with
# cruise off and is blocked with cruise on - confirmed by the tester).
CRUISE_ADDR = 0xFD18
CRUISE_MASK = 0x02

# --- Maps (MS43X001): name, src_off, src_page, size, [hook sites] ---
MAPS = [
    ('iga_ron98', 0x3315, 0x1D, 320, [0x2C648]),
    ('iga_e85',   0x3494, 0x1D, 320, [0x2C67C]),   # ignition E85
    ('af_target', 0x169C, 0x1F, 192, [0x3D402]),
    ('af_e85',    0x175C, 0x1F, 192, [0x3D412]),   # AFR target E85
    ('cam_ex',    0x2278, 0x1D, 36,  [0x339F8]),
    ('cam_in',    0x236C, 0x1D, 36,  [0x339CC]),
    ('iga_min_puc', 0x2FC9, 0x1D, 4,  [0x2D730, 0x2D8DC]),  # min ignition on overrun fuel cut
    ('ti_fac',    0x1984, 0x1F, 16,  [0x4AB78]),
    ('bc_mreq98', 0x1AFC, 0x1F, 144, [0x445A6]),   # Target Boost RON98 (6x12, 16b)
    ('bc_mreqE85',0x1B98, 0x1F, 144, [0x44598]),   # Target Boost E85 (6x12, 16b)
    ('bc_pilot',  0x19AC, 0x1F, 192, [0x443C2]),   # Pilot PWM (8x12, 16b)
    ('bc_fixpwm', 0x1994, 0x1F, 24,  [0x44356]),   # Open-Loop/Fixed PWM (12x1, 16b)
    ('n_sp_is',       0x3674, 0x1E, 12, [0x43726]),  # idle target (6, 16b)
    ('dri_n_sp_is',   0x1F74, 0x1E, 12, [0x43736]),  # idle target in drive
    ('acin_n_sp_is',  0x155E, 0x1E, 12, [0x43746]),  # idle target A/C on
    ('dri_acin_n_sp_is', 0x1F10, 0x1E, 12, [0x43756]),  # idle target in drive + A/C
    ('n_min_puc',       0x3CA7, 0x1D, 6, [0x437E6]),  # overrun cut-off rpm (6, 8b)
    ('n_min_accin_puc', 0x3C9B, 0x1D, 6, [0x43806]),  # anti-lag overrun cut-off rpm
]
# expected original bytes at every hook site (MOV R12,#off; MOV R13,#page)
def _hook_orig(off, page):
    return bytes([0xE6, 0xFC, off & 0xFF, (off >> 8) & 0xFF,
                  0xE6, 0xFD, page & 0xFF, 0x00])

# --- Per-slot constants: name, cal offset, read sites (MOVB/MOVBZ Rx,[cal]) ---
# The read instruction is 4 bytes: opcode, reg, addrLE(2). Address operand at +2.
CONSTS = [
    ('hys',       0x0BFD, R_HYS,       [0x301FE, 0x58CEA]),
    ('hysmax',    0x0BFF, R_HYSMAX,    [0x58CFC]),
    ('lc_iga98',  0x1331, R_LCIGA98,   [0x2C6C6]),   # c_lc_iga_ofs_ron98
    ('lc_igaE85', 0x1330, R_LCIGAE85,  [0x2C6C2]),   # c_lc_iga_ofs_e85
    ('ral_iga98', 0x1340, R_RALIGA98,  [0x2C6DA]),   # c_ral_iga_ofs_ron98
    ('ral_igaE85',0x133F, R_RALIGAE85, [0x2C6D6]),   # c_ral_iga_ofs_e85
    ('conf_lc',   0x132C, R_CONFLC,    [0x3FCF2]),   # c_conf_lc (0/1/2)
    ('lc_af98',   0x1333, R_LCAF98,    [0x3D43E]),   # c_lc_af_target_ron98
    ('lc_afE85',  0x1332, R_LCAFE85,   [0x3D43A]),   # c_lc_af_target_e85
    ('lc_nmax',   0x132F, R_LCNMAX,    [0x58CA2]),   # c_lc_n_max (active limiter site)
    ('ob_thr98',   0x1344, R_OBTHR98,    [0x444E2]), # c_ob_thr_ron98 (overboost threshold)
    ('ob_thrhys98',0x1346, R_OBTHRHYS98, [0x444D0]), # c_ob_thr_hys_ron98
    ('scr98',      0x132B, R_SCR98,      [0x445F6]), # c_bc_scr_req_ofs_ron98
    ('scrE85',     0x132A, R_SCRE85,     [0x445F2]), # c_bc_scr_req_ofs_e85
    ('ob_thrE85',   0x1343, R_OBTHRE85,    [0x444DE]), # c_ob_thr_e85
    ('ob_thrhysE85',0x1345, R_OBTHRHYSE85, [0x444CC]), # c_ob_thr_hys_e85
    # R1.2: no-lift-shift per slot (conf_nls + 7 parameters). Read sites in MS43X001
    # verified with Ghidra (identical to the pedal build). Shadows in free RAM 0x9E34-0x9E3B.
    ('conf_nls',   0x1334, R_CONFNLS,   [0x3FD44]),          # c_conf_nls (0/1)
    ('nls_vsmin',  0x1335, R_NLSVSMIN,  [0x3FD62]),          # c_nls_vs_min
    ('nls_pvsmin', 0x1336, R_NLSPVSMIN, [0x3FD6C, 0x3FD8E]), # c_nls_pvs_min (2 sites)
    ('nls_actnmax',0x1337, R_NLSACTNMAX,[0x3FD76]),          # c_nls_act_ofs_n_max
    ('nls_igaE85', 0x1338, R_NLSIGAE85, [0x2C6CC]),          # c_nls_iga_ofs_e85
    ('nls_iga98',  0x1339, R_NLSIGA98,  [0x2C6D0]),          # c_nls_iga_ofs_ron98
    ('nls_afE85',  0x133A, R_NLSAFE85,  [0x3D444]),          # c_nls_af_target_e85
    ('nls_af98',   0x133B, R_NLSAF98,   [0x3D448]),          # c_nls_af_target_ron98
]

# --- Cal layout (page 0x1C, 14-bit offsets; block 0x1400.. in free cal space) ---
# PEDHI/PEDLO are high-byte thresholds (pedal 0..~100=0x64 full on MS43X):
# press detected at high byte >= PEDHI, release at < PEDLO.
P = {'ARM': (0x1400, 500), 'IDLETO': (0x1402, 3000),
     # CONFIRMHOLD = cycles (10 ms) "+" must be held IN the menu to confirm the
     # selected slot (100 = ~1 s). Shorter than MENUOPEN.
     'CONFIRMHOLD': (0x140E, 100),
     'PEDHI': (0x1404, 0x3C), 'PEDLO': (0x1406, 0x10),
     # needle feedback per slot. While the menu is open the needle HOLDS on the
     # selected slot (see mt_done).
     'FBR0': (0x1408, 1000), 'FBR1': (0x140A, 2000), 'FBR2': (0x140C, 3000),
     # Live switching: MIL bit mask (which bit is the MIL, determine in the car)
     # and the MAXIMUM pedal position at which a live switch is applied (pedal high
     # byte, scale 0..~0x64 = 0..100 %). The change is applied as soon as the pedal
     # is BELOW this threshold. Default 0x32 (~50 %): switching in the whole part
     # load range (e.g. country road, pedal held), blocked only at high load / full
     # load where the transition would be bigger. Fine-tune in the car.
     # Offsets 0x1468/0x146A: free gap between the constant slot tables (<=0x1467)
     # and the release stamp (0x1470). NOT 0x1410 (the hys slot table lives there!).
     # MIL bit in the CAN lamp byte [0xFDAE] not confirmed yet (0x80/0x02 did not blink).
     # 0x00 = MIL dormant (no lamp bit) -> no spurious lamps; the needle is the
     # feedback. Enter the bit here once it is found.
     'MILMASK': (0x1468, 0x00), 'PEDLIFT': (0x146A, 0x32),
     # Menu control via the free "+" button (with cruise control OFF):
     #  MENUOPEN = cycles (10 ms) "+" must be held to open the menu (200 = ~2 s).
     #  MENUTMO  = cycles of inactivity in the menu, after that it closes
     #             automatically (500 = ~5 s).
     'MENUOPEN': (0x146C, 200), 'MENUTMO': (0x146E, 500)}
# Constant slot tables (3 bytes each: slot 0/1/2), 4-byte grid.
# 0x1410/0x1414 = hys/hysmax; 0x1430.. = LC/RAL ignition offsets (free up to 0x1460).
CONST_TAB = {'hys': 0x1410, 'hysmax': 0x1414,
             'lc_iga98': 0x1430, 'lc_igaE85': 0x1434,
             'ral_iga98': 0x1438, 'ral_igaE85': 0x143C,
             'conf_lc': 0x1440, 'lc_nmax': 0x1444,
             'lc_af98': 0x1448, 'lc_afE85': 0x144C,
             'ob_thr98': 0x1450, 'ob_thrhys98': 0x1454,
             'scr98': 0x1458, 'scrE85': 0x145C,
             'ob_thrE85': 0x1460, 'ob_thrhysE85': 0x1464}
STAGE_AXIS = 0x1418          # 3-byte axis [0,1,2] used as column headers in the XDF
# VIN gate (legacy). The firmware code still contains the check routine so the
# generated code stays byte-identical to the in-car tested build, but this
# open-source release always writes the hash FFFFFFFF = "no lock": the gate is
# permanently open and the patched file runs on any car.
VIN_HASH = 0x1420                    # 4 bytes
VIN = {'SRC': (0x1424, 2, 0x3C40), 'LEN': (0x1426, 2, 24), 'FBRPM': (0x1428, 2, 500)}
VIN_END = 0x142A                     # first free byte after the VIN block

# Map slot buffers from 0x1480, allocated automatically (0x1400-0x147F = params,
# constant slot tables, slot axis, VIN block)
DST = {}
_cur = 0x1480
for _nm, _so, _sp, _sz, _sites in MAPS:
    for _st in (1, 2):
        DST[(_nm, _st)] = _cur
        _cur += _sz
# R1.2: slot tables conf_nls + 7 NLS parameters (3 bytes each) behind the map copies.
# In the live build 0x1468 = MILMASK (not conf_nls as in the pedal build) -> all 8 dynamic.
for _nm in ('conf_nls', 'nls_vsmin', 'nls_pvsmin', 'nls_actnmax',
            'nls_igaE85', 'nls_iga98', 'nls_afE85', 'nls_af98'):
    CONST_TAB[_nm] = _cur
    _cur += 3
CAL_END = _cur               # first free byte after the cal block
STAMP_OFF = 0x1470            # 8-byte release stamp (version.stamp), in the cal block

# Note: the pops/overrun ignition maps (ip_iga_pu/puc/accin_puc) are interpolated
# generically in the MS43X through a flash descriptor table, not via an immediate
# pointer. They are deliberately NOT part of the map switch (they stay original/
# global) - the tuner edits them at their stock location. (A RAM live-buffer
# mechanism for them bricked during testing and was removed completely.)


def u16(v):
    return bytes([v & 0xFF, (v >> 8) & 0xFF])


def getter(nm, so, sp):
    """Slot getter: R12=off, R13=page. Slot 0 = stock, 1/2 = cal copy.
    If VINOK != 1, slot 0 is forced (never the case in this release, the VIN gate
    is always open)."""
    s1, s2 = DST[(nm, 1)], DST[(nm, 2)]
    pr = [('label', 'g_' + nm), ('PUSHPSW',)]
    pr += [('MOVBRM', 4, R_VINOK), ('CMPBRI', 4, 1), ('JMPR', 'Z', 'g_%s_v' % nm),
           ('MOVBRI', 4, 0), ('JMPR', 'UC', 'g_%s_use' % nm)]   # gate closed -> slot 0
    pr += [('label', 'g_%s_v' % nm), ('MOVBRM', 4, R_STAGE),
           ('label', 'g_%s_use' % nm),
           ('MOVWRI', 12, so), ('MOVWRI', 13, sp),          # default slot 0
           ('CMPBRI', 4, 1), ('JMPR', 'NZ', 'g_%s_1' % nm),
           ('MOVWRI', 12, s1), ('MOVWRI', 13, CAL_PAGE),
           ('label', 'g_%s_1' % nm),
           ('CMPBRI', 4, 2), ('JMPR', 'NZ', 'g_%s_2' % nm),
           ('MOVWRI', 12, s2), ('MOVWRI', 13, CAL_PAGE),
           ('label', 'g_%s_2' % nm),
           ('POPPSW',), ('RETS',)]
    return pr


def upd_const():
    """Fills the RAM shadows of the per-slot constants with the value of the
    current slot. Runs every cycle (at the end of ms_task)."""
    pr = [('label', 'upd_const'), ('PUSHPSW',)]
    for nm, _caloff, ram, _sites in CONSTS:
        base = CONST_TAB[nm]
        pr += [('MOVBRM', 4, R_STAGE),
               ('CMPBRI', 4, 1), ('JMPR', 'Z', 'uc_%s_1' % nm),
               ('CMPBRI', 4, 2), ('JMPR', 'Z', 'uc_%s_2' % nm),
               ('MOVBRM', 5, CAL + base + 0), ('JMPR', 'UC', 'uc_%s_set' % nm),
               ('label', 'uc_%s_1' % nm), ('MOVBRM', 5, CAL + base + 1),
               ('JMPR', 'UC', 'uc_%s_set' % nm),
               ('label', 'uc_%s_2' % nm), ('MOVBRM', 5, CAL + base + 2),
               ('label', 'uc_%s_set' % nm), ('MOVBMR', 5, ram)]
    pr += [('POPPSW',), ('RETS',)]
    return pr


def program():
    pr = []
    if RAMTEST:
        # Minimal diagnostic build: only write/read back 0x9E10 -> needle.
        pr += [('label', 'rpm_override'), ('PUSHPSW',),
               ('MOVWRI', 12, 2345), ('MOVWMR', 12, R_STAGE),
               ('MOVWRI', 12, 0), ('MOVWRM', 12, R_STAGE),
               ('POPPSW',), ('RETS',)]
        pr += [('label', 'mil_helper'), ('PUSHPSW',),
               ('MOVBMR', 4, EFE7), ('POPPSW',), ('RETS',)]
        return pr
    if PEDTEST is not None:
        # Needle = [PEDTEST] >> 4 (makes the throttle pedal visible). Engine off,
        # ignition on, press the pedal slowly -> the needle must follow. If not,
        # the address is wrong or the value is not updated with the engine off.
        pr += [('label', 'rpm_override'), ('PUSHPSW',),
               ('MOVBZRM', 12, PEDTEST + 1),   # high byte (ov_pvs_av+1), 0..255
               ('POPPSW',), ('RETS',)]
        pr += [('label', 'mil_helper'), ('PUSHPSW',),
               ('MOVBMR', 4, EFE7), ('POPPSW',), ('RETS',)]
        return pr
    if DECTEST:
        # Decoder test: needle = decoded MFL state [0x80B6] as a clear rpm value.
        #   1(active)->1000, 2("+")->2000, 3("-")->3000, 4("+"held)->4000,
        #   5(set)->5000, 6("-"held)->6000, 7(idle)->700, otherwise->200.
        _map = [(1, 1000), (2, 2000), (3, 3000), (4, 4000), (5, 5000), (6, 6000), (7, 700)]
        pr += [('label', 'rpm_override'), ('PUSHPSW',), ('MOVBRM', 4, 0x80B6)]
        for _st, _rpm in _map:
            pr += [('CMPBRI', 4, _st), ('JMPR', 'Z', 'dt_%d' % _st)]
        pr += [('MOVWRI', 12, 200), ('JMPR', 'UC', 'dt_end')]
        for _st, _rpm in _map:
            pr += [('label', 'dt_%d' % _st), ('MOVWRI', 12, _rpm), ('JMPR', 'UC', 'dt_end')]
        pr += [('label', 'dt_end'), ('POPPSW',), ('RETS',)]
        pr += [('label', 'mil_helper'), ('PUSHPSW',),
               ('MOVBMR', 4, EFE7), ('POPPSW',), ('RETS',)]
        return pr
    if HBTEST:
        # Heartbeat: does the EFE7 hook -> mil_helper -> our code run? If yes,
        # mil_helper sets FBACT=1/FBRPM=2500 every cycle -> needle fixed at 2500.
        # If the needle shows the real rpm -> the EFE7 hook does NOT fire (= root cause).
        pr += [('label', 'rpm_override'), ('PUSHPSW',),
               ('MOVBRM', 4, R_FBACT), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'hb_real'),
               ('MOVWRM', 12, R_FBRPM), ('JMPR', 'UC', 'hb_end'),
               ('label', 'hb_real'), ('MOVWRM', 12, RPM16),
               ('label', 'hb_end'), ('POPPSW',), ('RETS',)]
        pr += [('label', 'mil_helper'), ('PUSHPSW',), ('PUSHR', 5),
               ('MOVWRI', 5, 2500), ('MOVWMR', 5, R_FBRPM),
               ('MOVBRI', 5, 1), ('MOVBMR', 5, R_FBACT),
               ('MOVBMR', 4, EFE7),
               ('POPR', 5), ('POPPSW',), ('RETS',)]
        return pr
    # ===== Live state machine (switching while driving) =====
    # Trigger: steering wheel cruise button "+"/"-" (edge). The change is only
    # queued and applied when lifting off the throttle (pedal high byte < PEDLIFT),
    # so there is no load step. The needle shows the slot as before.
    pr += [('label', 'ms_task'),
           ('PUSHR', 4), ('PUSHR', 5), ('PUSHPSW',),
           # signature init
           ('MOVWRM', 4, R_SIG), ('CMPWRI', 4, 0xA55A), ('JMPR', 'Z', 'mt_inited'),
           ('MOVBRI', 4, 0),
           ('MOVBMR', 4, R_STAGE), ('MOVBMR', 4, R_FBACT), ('MOVBMR', 4, R_FBHOLD),
           ('MOVBMR', 4, R_PENDREQ), ('MOVBMR', 4, R_MFLPREV), ('MOVBMR', 4, R_BLINK),
           ('MOVBMR', 4, R_PENDING), ('MOVBMR', 4, R_MENU), ('MOVBMR', 4, R_HOLDCNT),
           ('MOVBMR', 4, R_DNCNT),
           ('MOVWRI', 4, 0), ('MOVWMR', 4, R_MENUTO),
           ('CALLSL', CODE_SEG, 'vin_check'),
           ('MOVWRI', 4, 0xA55A), ('MOVWMR', 4, R_SIG),
           ('label', 'mt_inited'),
           # VIN gate closed -> force slot 0, nothing else (always open in this release)
           ('MOVBRM', 4, R_VINOK), ('CMPBRI', 4, 1), ('JMPR', 'Z', 'mt_vin_ok'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_STAGE), ('MOVBMR', 4, R_PENDREQ),
           ('JMPA', 'UC', 'mt_done'),
           ('label', 'mt_vin_ok'),
           # count down the feedback hold (limits the needle sweep in time)
           ('MOVBRM', 4, R_FBHOLD), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'mt_nofb'),
           ('SUBBS', 4, 1), ('MOVBMR', 4, R_FBHOLD),
           ('CMPBRI', 4, 0), ('JMPR', 'NZ', 'mt_nofb'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_FBACT),
           ('label', 'mt_nofb'),
           # --- Trigger: "+" MENU (only with CRUISE CONTROL OFF) ---
           # Holding "+" for ~MENUOPEN cycles opens the menu. In the menu: "+" SHORT =
           # slot up, "-" SHORT = slot down (needle blip shows the selected slot),
           # "+" HOLD for ~CONFIRMHOLD cycles = confirm -> queue the slot, close the
           # menu (applied on throttle lift). After MENUTMO cycles without a button
           # the menu closes WITHOUT applying (cancel). Long "-" stays RAL (long "-"
           # is ignored in the menu), "I/O" stays LC. Cruise control on -> menu
           # closes immediately, selection discarded, buttons untouched.
           # --- build the synthetic button byte [MFL] from the decoded state [0x80B6] ---
           #   "+" (state 2 or 4) -> bit 0x08 ; "-" (state 3 or 6) -> bit 0x02 ; otherwise 0
           ('MOVBRI', 4, 0), ('MOVBRM', 5, MFL_DEC),
           ('CMPBRI', 5, 2), ('JMPR', 'Z', 'sm_up'),
           ('CMPBRI', 5, 4), ('JMPR', 'NZ', 'sm_chkdn'),
           ('label', 'sm_up'), ('MOVBRI', 4, 0x08),
           ('label', 'sm_chkdn'),
           ('CMPBRI', 5, 3), ('JMPR', 'Z', 'sm_dn'),
           ('CMPBRI', 5, 6), ('JMPR', 'NZ', 'sm_set'),
           ('label', 'sm_dn'), ('ADDBS', 4, 2),
           ('label', 'sm_set'), ('MOVBMR', 4, MFL),
           ('MOVBRM', 4, CRUISE_ADDR), ('ANDBI', 4, CRUISE_MASK),
           ('CMPBRI', 4, 0), ('JMPR', 'Z', 'mm_croff'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_MENU), ('MOVBMR', 4, R_HOLDCNT),
           ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_croff'),
           ('MOVBRM', 4, R_MENU), ('CMPBRI', 4, 0), ('JMPA', 'NZ', 'mm_open'),
           # --- menu CLOSED: wait for a long "+" hold ---
           ('MOVBRM', 4, MFL), ('ANDBI', 4, MFL_UP), ('CMPBRI', 4, 0), ('JMPR', 'NZ', 'mm_held'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_HOLDCNT), ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_held'),
           ('MOVBRM', 5, R_HOLDCNT), ('ADDBS', 5, 1), ('MOVBMR', 5, R_HOLDCNT),
           ('MOVBRM', 4, CAL + P['MENUOPEN'][0]), ('CMPBRR', 5, 4), ('JMPA', 'C', 'mm_store'),
           # held long enough -> open the menu, PENDING = current slot, blip
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_MENU),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_HOLDCNT),
           ('MOVWRM', 4, CAL + P['MENUTMO'][0]), ('MOVWMR', 4, R_MENUTO),
           ('MOVBRM', 4, R_STAGE), ('MOVBMR', 4, R_PENDING),
           ('CALLSL', CODE_SEG, 'show_slot'),
           ('JMPA', 'UC', 'mm_store'),
           # --- menu OPEN ---
           ('label', 'mm_open'),
           # count down the inactivity timeout; 0 -> CANCEL (close, do NOT apply)
           ('MOVWRM', 4, R_MENUTO), ('SUBS', 4, 1), ('MOVWMR', 4, R_MENUTO),
           ('CMPWRI', 4, 0), ('JMPR', 'NZ', 'mm_keys'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_MENU),
           ('MOVBMR', 4, R_HOLDCNT), ('MOVBMR', 4, R_DNCNT),
           ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_keys'),
           # ===== "+" button: SHORT = slot up, LONG = confirm =====
           ('MOVBRM', 4, MFL), ('ANDBI', 4, MFL_UP),          # RL4 = "+" now
           ('MOVBRM', 5, R_MFLPREV), ('ANDBI', 5, MFL_UP),    # RL5 = "+" before
           ('CMPBRI', 4, 0), ('JMPA', 'NZ', 'mm_up_dn'),
           # "+" released now
           ('CMPBRI', 5, 0), ('JMPA', 'Z', 'mm_chk_dn'),      # was released too -> idle
           # release edge "+": short tap? (0 < HOLDCNT < CONFIRMHOLD)
           ('MOVBRM', 4, R_HOLDCNT), ('CMPBRI', 4, 0), ('JMPA', 'Z', 'mm_up_relzero'),
           ('MOVBRM', 5, CAL + P['CONFIRMHOLD'][0]), ('CMPBRR', 4, 5), ('JMPA', 'NC', 'mm_up_relzero'),
           # short tap -> slot up (cyclic 0->1->2->0)
           ('MOVBRM', 4, R_PENDING), ('ADDBS', 4, 1),
           ('CMPBRI', 4, 3), ('JMPR', 'NZ', 'mm_up2'), ('MOVBRI', 4, 0),
           ('label', 'mm_up2'), ('MOVBMR', 4, R_PENDING),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_HOLDCNT), ('JMPA', 'UC', 'mm_changed'),
           ('label', 'mm_up_relzero'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_HOLDCNT), ('JMPA', 'UC', 'mm_chk_dn'),
           ('label', 'mm_up_dn'),
           # "+" pressed now
           ('CMPBRI', 5, 0), ('JMPA', 'NZ', 'mm_up_held'),
           # fresh press edge -> start the counter (do NOT change the slot yet)
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_HOLDCNT), ('JMPA', 'UC', 'mm_chk_dn'),
           ('label', 'mm_up_held'),
           # still held: only count if a counter is running (!=0);
           # otherwise it is the press that opened the menu -> ignore until released.
           ('MOVBRM', 4, R_HOLDCNT), ('CMPBRI', 4, 0), ('JMPA', 'Z', 'mm_chk_dn'),
           ('ADDBS', 4, 1), ('MOVBMR', 4, R_HOLDCNT),
           ('MOVBRM', 5, CAL + P['CONFIRMHOLD'][0]), ('CMPBRR', 4, 5), ('JMPA', 'C', 'mm_chk_dn'),
           # >= CONFIRMHOLD -> CONFIRM: queue the slot, close the menu
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_PENDREQ),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_MENU), ('MOVBMR', 4, R_HOLDCNT), ('MOVBMR', 4, R_DNCNT),
           ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_chk_dn'),
           # ===== "-" button: SHORT = slot down; LONG = RAL (ignored by the menu) =====
           ('MOVBRM', 4, MFL), ('ANDBI', 4, MFL_DN),          # RL4 = "-" now
           ('MOVBRM', 5, R_MFLPREV), ('ANDBI', 5, MFL_DN),    # RL5 = "-" before
           ('CMPBRI', 4, 0), ('JMPA', 'NZ', 'mm_dn_dn'),
           # "-" released now
           ('CMPBRI', 5, 0), ('JMPA', 'Z', 'mm_store'),       # was released too -> idle
           # release edge "-": short tap? (0 < DNCNT < CONFIRMHOLD)
           ('MOVBRM', 4, R_DNCNT), ('CMPBRI', 4, 0), ('JMPA', 'Z', 'mm_dn_relzero'),
           ('MOVBRM', 5, CAL + P['CONFIRMHOLD'][0]), ('CMPBRR', 4, 5), ('JMPA', 'NC', 'mm_dn_relzero'),
           # short tap -> slot down (cyclic 0->2->1->0)
           ('MOVBRM', 4, R_PENDING), ('CMPBRI', 4, 0), ('JMPR', 'NZ', 'mm_dn2'), ('MOVBRI', 4, 3),
           ('label', 'mm_dn2'), ('SUBBS', 4, 1), ('MOVBMR', 4, R_PENDING),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_DNCNT), ('JMPA', 'UC', 'mm_changed'),
           ('label', 'mm_dn_relzero'),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_DNCNT), ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_dn_dn'),
           # "-" pressed now
           ('CMPBRI', 5, 0), ('JMPA', 'NZ', 'mm_dn_held'),
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_DNCNT), ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_dn_held'),
           ('MOVBRM', 4, R_DNCNT), ('CMPBRI', 4, 0), ('JMPA', 'Z', 'mm_store'),
           ('ADDBS', 4, 1), ('MOVBMR', 4, R_DNCNT),
           ('MOVBRM', 5, CAL + P['CONFIRMHOLD'][0]), ('CMPBRR', 4, 5), ('JMPA', 'C', 'mm_store'),
           # >= CONFIRMHOLD -> long "-" = RAL, counted as a hold (no tap any more)
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_DNCNT), ('JMPA', 'UC', 'mm_store'),
           ('label', 'mm_changed'),
           # slot changed: reload the timeout + needle blip of the selected slot
           ('MOVWRM', 4, CAL + P['MENUTMO'][0]), ('MOVWMR', 4, R_MENUTO),
           ('MOVBRM', 4, R_PENDING), ('CALLSL', CODE_SEG, 'show_slot'),
           # remember the current MFL state for the next edge
           ('label', 'mm_store'),
           ('MOVBRM', 4, MFL), ('MOVBMR', 4, R_MFLPREV),
           # --- apply on throttle lift ---
           ('MOVBRM', 4, R_PENDREQ), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'mt_done'),
           ('MOVBZRM', 4, PED + 1), ('MOVWRM', 5, CAL + P['PEDLIFT'][0]),
           ('CMPWRR', 4, 5), ('JMPR', 'NC', 'mt_done'),   # pedal >= threshold -> keep waiting
           ('MOVBRM', 4, R_PENDING), ('MOVBMR', 4, R_STAGE),
           ('MOVBRI', 4, 0), ('MOVBMR', 4, R_PENDREQ),
           ('MOVBRM', 4, R_STAGE), ('CALLSL', CODE_SEG, 'show_slot'),   # needle sweep
           ('label', 'mt_done'),
           # menu open -> the needle HOLDS on the currently selected slot. Menu
           # closed -> ~1 s hold (FBHOLD), then the real rpm.
           ('MOVBRM', 4, R_MENU), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'mt_nohold'),
           ('MOVBRM', 4, R_PENDING), ('CALLSL', CODE_SEG, 'show_slot'),
           ('label', 'mt_nohold'),
           ('CALLSL', CODE_SEG, 'upd_const'),             # sync constant shadows
           ('POPPSW',), ('POPR', 5), ('POPR', 4), ('RETS',)]

    # show_slot: needle blip for the slot in RL4 (0/1/2). The map switch itself
    # is not touched - only the feedback (FBRPM) is set.
    pr += [('label', 'show_slot'),
           ('PUSHPSW',),
           ('CMPBRI', 4, 1), ('JMPR', 'Z', 'ss_1'),
           ('CMPBRI', 4, 2), ('JMPR', 'Z', 'ss_2'),
           ('MOVWRM', 5, CAL + P['FBR0'][0]), ('JMPR', 'UC', 'ss_set'),
           ('label', 'ss_1'), ('MOVWRM', 5, CAL + P['FBR1'][0]), ('JMPR', 'UC', 'ss_set'),
           ('label', 'ss_2'), ('MOVWRM', 5, CAL + P['FBR2'][0]),
           ('label', 'ss_set'),
           ('MOVWMR', 5, R_FBRPM),
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_FBACT),
           ('MOVBRI', 4, 100), ('MOVBMR', 4, R_FBHOLD),
           ('POPPSW',), ('RETS',)]

    # rpm_override (replaces MOV R12,[E0E4])
    if PROBEHC:
        # DIAGNOSTICS: full ms_task runs; the needle shows the menu state.
        #   ms_task init never ran -> 1000 ; menu open -> 4000 ;
        #   "+" counter running (HOLDCNT!=0) -> 2000 ; otherwise idle -> 500.
        pr += [('label', 'rpm_override'), ('PUSHPSW',),
               ('MOVWRM', 4, R_SIG), ('CMPWRI', 4, 0xA55A), ('JMPR', 'Z', 'ph_run'),
               ('MOVWRI', 12, 1000), ('JMPR', 'UC', 'ov_end'),
               ('label', 'ph_run'),
               ('MOVBRM', 4, R_VINOK), ('CMPBRI', 4, 1), ('JMPR', 'Z', 'ph_vok'),
               ('MOVWRI', 12, 800), ('JMPR', 'UC', 'ov_end'),   # VIN gate closed -> 800
               ('label', 'ph_vok'),
               ('MOVBRM', 4, R_MENU), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'ph_m0'),
               ('MOVWRI', 12, 4000), ('JMPR', 'UC', 'ov_end'),
               ('label', 'ph_m0'),
               ('MOVBRM', 4, R_HOLDCNT), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'ph_idle'),
               ('MOVWRI', 12, 2000), ('JMPR', 'UC', 'ov_end'),
               ('label', 'ph_idle'), ('MOVWRI', 12, 500),
               ('label', 'ov_end'), ('POPPSW',), ('RETS',)]
    else:
        pr += [('label', 'rpm_override'),
               ('PUSHPSW',),
               ('MOVWRM', 4, R_SIG), ('CMPWRI', 4, 0xA55A), ('JMPR', 'NZ', 'ov_real'),
               ('MOVBRM', 4, R_FBACT), ('CMPBRI', 4, 0), ('JMPR', 'Z', 'ov_real'),
               ('MOVWRM', 12, R_FBRPM), ('JMPR', 'UC', 'ov_end'),
               ('label', 'ov_real'), ('MOVWRM', 12, RPM16),
               ('label', 'ov_end'), ('POPPSW',), ('RETS',)]

    # mil_helper (replaces MOVB [EFE7],RL4): drives ms_task; RL4 = DME lamp byte
    # (from m_FDAE). While the menu is open the MIL blinks: in the on phase the MIL
    # bit (MILMASK) is set in the status byte, in the off phase it is left
    # unchanged (a real fault therefore stays visible).
    pr += [('label', 'mil_helper'),
           ('PUSHPSW',), ('PUSHR', 5), ('PUSHR', 6),
           ('CALLSL', CODE_SEG, 'ms_task'),                 # R4 stays = status byte
           # MIL blinks ONLY while the menu is open (fast). Menu closed -> no blinking.
           # (MILMASK currently 0x00 -> ORs nothing, MIL stays dormant until the bit is found.)
           ('MOVBRM', 5, R_MENU), ('CMPBRI', 5, 0), ('JMPR', 'Z', 'mh_write'),
           ('MOVBRM', 5, R_BLINK), ('ADDBS', 5, 1), ('MOVBMR', 5, R_BLINK),
           ('ANDBI', 5, 0x08),                              # fast (~0.16 s period)
           ('JMPR', 'Z', 'mh_write'),
           ('label', 'mh_on'),
           ('MOVBRM', 6, CAL + P['MILMASK'][0]),            # RL6 = MIL mask
           ('ORBRR', 4, 6),                                 # status byte |= mask
           ('label', 'mh_write'),
           ('MOVBMR', 4, EFE7),
           ('POPR', 6), ('POPR', 5), ('POPPSW',), ('RETS',)]

    # one getter per map
    for nm, so, sp, sz, sites in MAPS:
        pr += getter(nm, so, sp)

    # upd_const
    pr += upd_const()

    # vin_check (legacy): Fletcher-16 over the UIF, compared against the hash.
    #   Hash == FFFFFFFF -> no lock (always the case in this release).
    # R4=s1, R5=s2, R6=UIF ptr, R7=temp/byte, R9=counter.
    pr += [('label', 'vin_check'),
           ('PUSHPSW',), ('PUSHR', 5), ('PUSHR', 6), ('PUSHR', 7), ('PUSHR', 9),
           # hash == FFFFFFFF ? -> no lock
           ('MOVWRM', 4, CAL + VIN_HASH), ('CMPWRI', 4, 0xFFFF), ('JMPR', 'NZ', 'vc_do'),
           ('MOVWRM', 4, CAL + VIN_HASH + 2), ('CMPWRI', 4, 0xFFFF), ('JMPR', 'NZ', 'vc_do'),
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_VINOK), ('JMPR', 'UC', 'vc_end'),
           ('label', 'vc_do'),
           ('MOVWRI', 4, 0), ('MOVWRI', 5, 0),               # s1=0, s2=0
           ('MOVWRM', 6, CAL + VIN['SRC'][0]), ('MOVWRM', 9, CAL + VIN['LEN'][0]),
           ('label', 'vc_loop'),
           ('MOVWRI', 7, 0), ('EXTP0',), ('MOVBRIND', 7, 6),  # R7 = UIF byte (0-ext)
           ('ADDWRR', 4, 7),                                  # s1 += b
           ('ADDWRR', 5, 4),                                  # s2 += s1
           ('ADDS', 6, 1), ('SUBS', 9, 1), ('JMPR', 'NZ', 'vc_loop'),
           # compare s1/s2 against the stored hash
           ('MOVWRM', 7, CAL + VIN_HASH), ('CMPWRR', 4, 7), ('JMPR', 'NZ', 'vc_fail'),
           ('MOVWRM', 7, CAL + VIN_HASH + 2), ('CMPWRR', 5, 7), ('JMPR', 'NZ', 'vc_fail'),
           ('MOVBRI', 4, 1), ('MOVBMR', 4, R_VINOK), ('JMPR', 'UC', 'vc_end'),
           ('label', 'vc_fail'), ('MOVBRI', 4, 0), ('MOVBMR', 4, R_VINOK),
           ('label', 'vc_end'),
           ('POPR', 9), ('POPR', 7), ('POPR', 6), ('POPR', 5), ('POPPSW',), ('RETS',)]
    return pr


def check_base(d):
    if len(d) != 0x80000:
        return False, 'Not a 512 KiB file (%d bytes)' % len(d)
    for nm, so, sp, sz, sites in MAPS:
        exp = _hook_orig(so, sp)
        for site in sites:
            if bytes(d[site:site + 8]) != exp:
                return False, ('Hook %05X (%s) does not match: is %s, expected %s'
                               % (site, nm, bytes(d[site:site + 8]).hex(), exp.hex()))
    if bytes(d[SITE_EFE7:SITE_EFE7 + 4]) != bytes.fromhex('f7f8e7ef'):
        return False, 'CAN hook 55474 does not match'
    if bytes(d[SITE_CAN:SITE_CAN + 4]) != bytes.fromhex('f2fce4e0'):
        return False, 'CAN hook 55498 does not match'
    return True, 'MS43X001 detected'


def patch(d, slot_src=None):
    ok, reason = check_base(d)
    if not ok:
        raise ValueError(reason)
    # Slot sources (slot 2/3 from separate bins): {stage: bytes}, stage 1 -> slot 2,
    # stage 2 -> slot 3. Every source must be the same firmware (same offsets);
    # only the switched maps/constants are read, the rest of the source file
    # is not touched. Same as the pedal build.
    slot_src = dict(slot_src or {})
    for st, src in slot_src.items():
        oks, rs = check_base(src)
        if not oks:
            raise ValueError('Slot %d source does not match: %s' % (st + 1, rs))
    log = []
    info = {}

    if RAMTEST or PEDTEST is not None or DECTEST or HBTEST:
        code, labels = asm166.assemble(program(), CODE_BASE_OFF)
        if set(d[CODE_FILE:CODE_FILE + len(code)]) != {0xFF}:
            raise ValueError('Code area not empty')
        d[CODE_FILE:CODE_FILE + len(code)] = code
        cs = lambda lab: bytes([0xDA, CODE_SEG]) + u16(labels[lab])
        d[SITE_EFE7:SITE_EFE7 + 4] = cs('mil_helper')
        d[SITE_CAN:SITE_CAN + 4] = cs('rpm_override')
        _diag = ('RAM' if RAMTEST else 'DEC [80B6]' if DECTEST else 'HEARTBEAT' if HBTEST
                 else 'PED 0x%04X' % PEDTEST)
        log.append('DIAG build (%s): only CAN/needle hooked' % _diag)
        return log, info

    log.append('%d hook sites verified' % sum(len(s) for *_, s in MAPS))

    # check that the cal block is free
    if set(d[CAL + 0x1400:CAL + CAL_END]) != {0xFF}:
        raise ValueError('Cal block 0x%05X-0x%05X not empty (collision?)'
                         % (CAL + 0x1400, CAL + CAL_END - 1))
    log.append('Cal block free up to 0x%04X' % CAL_END)

    # Parameter
    for nm, (off, val) in P.items():
        d[CAL + off:CAL + off + 2] = u16(val)

    # Map slot copies: slot from its own slot bin, otherwise from the host bin.
    for nm, so, sp, sz, sites in MAPS:
        srcphys = sp * 0x4000 + so
        for st in (1, 2):
            da = DST[(nm, st)]
            base = slot_src.get(st, d)
            d[CAL + da:CAL + da + sz] = base[srcphys:srcphys + sz]
    log.append('%d map copies (%d from slot sources)'
               % (len(MAPS) * 2, len(MAPS) * len(slot_src)))

    # Constant slot tables: slot 0 = host, slot 1/2 from slot bin, otherwise host.
    for nm, caloff, ram, sites in CONSTS:
        orig = d[CAL + caloff]
        vals = [orig, orig, orig]
        for st in (1, 2):
            src = slot_src.get(st)
            if src is not None:
                vals[st] = src[CAL + caloff]
        d[CAL + CONST_TAB[nm]:CAL + CONST_TAB[nm] + 3] = bytes(vals)
    # slot axis [0,1,2] (column headers in the XDF)
    d[CAL + STAGE_AXIS:CAL + STAGE_AXIS + 3] = bytes([0, 1, 2])
    log.append('Constant slot tables + slot axis written')

    # VIN block: always "no lock" (hash FFFFFFFF), the gate stays open
    if set(d[CAL + VIN_HASH:CAL + VIN_END]) - {0xFF}:
        raise ValueError('VIN cal area not empty')
    d[CAL + VIN_HASH:CAL + VIN_HASH + 4] = b'\xFF\xFF\xFF\xFF'
    log.append('No VIN lock (hash=FFFFFFFF), runs on any car')
    for nm in ('SRC', 'LEN', 'FBRPM'):
        off, sz, val = VIN[nm]
        d[CAL + off:CAL + off + 2] = u16(val)

    # assemble the code
    code, labels = asm166.assemble(program(), CODE_BASE_OFF)
    if set(d[CODE_FILE:CODE_FILE + len(code)]) != {0xFF}:
        raise ValueError('Code area 0x%05X-0x%05X not empty'
                         % (CODE_FILE, CODE_FILE + len(code) - 1))
    d[CODE_FILE:CODE_FILE + len(code)] = code
    log.append('Code: %d bytes @ 0x%05X' % (len(code), CODE_FILE))

    def callseg(lab):
        return bytes([0xDA, CODE_SEG]) + u16(labels[lab])
    # map hooks: 8 bytes -> CALLS getter (4) + 2x NOP (4)
    for nm, so, sp, sz, sites in MAPS:
        for site in sites:
            d[site:site + 4] = callseg('g_' + nm)
            d[site + 4:site + 8] = bytes([0xCC, 0x00, 0xCC, 0x00])
    # CAN hooks
    d[SITE_EFE7:SITE_EFE7 + 4] = callseg('mil_helper')
    d[SITE_CAN:SITE_CAN + 4] = callseg('rpm_override')
    # constant read redirect: address operand (at +2) -> RAM shadow
    for nm, caloff, ram, sites in CONSTS:
        for site in sites:
            if bytes(d[site + 2:site + 4]) != u16(caloff):
                raise ValueError('Const read %05X: operand %s != %04X'
                                 % (site, bytes(d[site + 2:site + 4]).hex(), caloff))
            d[site + 2:site + 4] = u16(ram)
    log.append('Hooks written (%d map sites + 2 CAN + %d const reads)'
               % (sum(len(s) for *_, s in MAPS),
                  sum(len(s) for *_, s in CONSTS)))
    # release stamp (not read by the firmware; only used for detection)
    if set(d[CAL + STAMP_OFF:CAL + STAMP_OFF + version.STAMP_LEN]) != {0xFF}:
        raise ValueError('Stamp area @%05X not empty' % (CAL + STAMP_OFF))
    d[CAL + STAMP_OFF:CAL + STAMP_OFF + version.STAMP_LEN] = version.stamp('ms43xlive')
    info['release'] = version.TAG
    log.append('Release stamp %s (Live/L) @%05X' % (version.TAG, CAL + STAMP_OFF))
    return log, info


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if len(args) != 2:
        print(__doc__)
        sys.exit(1)
    d = bytearray(open(args[0], 'rb').read())
    try:
        log, info = patch(d)
    except ValueError as e:
        sys.exit('ERROR: %s' % e)
    open(args[1], 'wb').write(bytes(d))
    print('--- MS43X Patch OK: %s' % args[1])
    for l in log:
        print('   ' + l)
    print('\nCorrect the checksum (e.g. MS4x tool). Bench test with recovery is mandatory.')


if __name__ == '__main__':
    main()
