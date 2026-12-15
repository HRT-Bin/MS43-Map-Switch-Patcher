#!/usr/bin/env python3
"""Central release number and branding for all HRT Performance Map Switch files
(engines, XDF, GUI).

Scheme Major.Minor: big changes raise MAJOR, small fixes raise MINOR
(e.g. R1 -> R1.1). Raise MAJOR or MINOR for EVERY release and extend the
CHANGELOG. The number ends up in:
  - output file names          (e.g. <bin>_MS43X_R1.2_MAPSWITCH.bin)
  - the patched bin            (8-byte stamp 'MSRV' + major(u16) + product + minor)
  - the XDF                    (header + entry MS_release)

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
MAJOR = 1
MINOR = 2
DATE = '2026-10-24'

VENDOR = 'HRT Performance'
PRODUCT = 'HRT Performance Map Switch'
URL = 'https://hrtperformance-ulm.de'


def tag_of(major, minor):
    """R1 for minor 0, otherwise R1.1 etc."""
    return 'R%d' % major if not minor else 'R%d.%d' % (major, minor)


TAG = tag_of(MAJOR, MINOR)
RELEASE = MAJOR          # compatibility: the u16 major in the stamp (bytes 4-5)


def xdf_banner(variant=''):
    """Text placed at the start of the XDF header description."""
    v = ' (%s)' % variant if variant else ''
    return '%s%s %s (%s) - free and open source - %s. ' % (PRODUCT, v, TAG, DATE, URL)


CHANGELOG = [
    ('R1.2', '2026-10-24',
     'MS43X: no-lift-shift is now FULLY per slot. Besides c_conf_nls (since R1.1) '
     'the 7 NLS parameters are switched per slot as well: c_nls_vs_min, c_nls_pvs_min, '
     'c_nls_act_ofs_n_max, c_nls_iga_ofs_ron98/e85, c_nls_af_target_ron98/e85 '
     '(RAM shadows 0x9E2B-0x9E31, slot tables behind the map copies, read sites '
     '0x3FD62/6C/8E/76, 0x2C6CC/D0, 0x3D444/48 verified with Ghidra). '
     '069 unchanged.'),
    ('R1.1', '2026-10-22',
     'MS43X: no-lift-shift (c_conf_nls) switchable per slot (RAM shadow 0x9E2A, '
     'redirect 0x3FD44, slot table 0x1468). Launch control AND no-lift-shift can '
     'now be on/off per slot. c_conf_ral stays global for now. XDF description of '
     'the RAL ignition offsets fixed (was wrongly "no lift shift", now "rolling '
     'anti lag"). 069 unchanged.'),
    ('R1', '2026-10-20',
     'First numbered release. MS43X 18 maps + 16 constants, 069 13 maps + 3 '
     'constants, 069 code at 0x4C000 (community patchlist compatible), English '
     'XDF, disabled constants and switched stock maps marked, release stamp in the bin.'),
]

STAMP_MAGIC = b'MSRV'
STAMP_LEN = 8
PRODUCT_CODE = {'ms43x': ord('X'), 'ms430069': ord('9'), 'ms43xlive': ord('L'),
                'ms42': ord('2'), 'ms451': ord('5')}


def stamp(product):
    """8 bytes: 'MSRV' + major (u16 LE) + product code + minor.
    R1 stamps have minor 0 (byte 7 = 0x00) -> backwards compatible."""
    return STAMP_MAGIC + bytes([MAJOR & 0xFF, MAJOR >> 8,
                                PRODUCT_CODE[product], MINOR & 0xFF])


def read_stamp(d, off):
    """-> (major, product code, minor) or None if there is no stamp at off."""
    s = bytes(d[off:off + STAMP_LEN])
    if len(s) < STAMP_LEN or s[:4] != STAMP_MAGIC:
        return None
    return s[4] | (s[5] << 8), s[6], s[7]
