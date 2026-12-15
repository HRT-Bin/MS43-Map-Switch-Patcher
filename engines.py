#!/usr/bin/env python3
"""HRT Performance Map Switch - product/engine registry for the GUI and scripts.

Every ECU = one engine with the same interface:
  detect(raw)    -> (ok, reason)      is this the right ECU / firmware?
  patch(raw)     -> (out_bytes, info) patched bin
  xdf()          -> str               matching XDF for TunerPro

Adding a product = a new engine class + register(). Nothing else.

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
import os
import version

HERE = os.path.dirname(os.path.abspath(__file__))


def _p(name):
    return os.path.join(HERE, name)


def _find_xdf(*needles):
    """Find an XDF in the module folder whose name contains all needles (lower)."""
    for fn in sorted(os.listdir(HERE)):
        low = fn.lower()
        if low.endswith('.xdf') and all(n in low for n in needles):
            return _p(fn)
    return None


class Engine:
    id = ''
    name = ''
    ecu = ''
    size = 0x80000

    stamp_off = None      # file offset of the release stamp
    hook_probe = None     # hook site: CALLS <hook_seg> = already patched
    hook_seg = None
    base_xdf = None

    @property
    def release(self):
        return version.TAG

    def patched_info(self, raw):
        """Is this bin already patched? -> 'R<n>', 'before R1 (no stamp)' or None."""
        st = version.read_stamp(raw, self.stamp_off) if self.stamp_off else None
        if st:
            # stamp of another product (e.g. live 'L' instead of pedal 'X' at the
            # same place) -> not our product, no hook fallback.
            if st[1] == version.PRODUCT_CODE.get(self.id):
                return version.tag_of(st[0], st[2])   # (major, product, minor)
            return None
        if (self.hook_probe is not None and len(raw) > self.hook_probe
                and raw[self.hook_probe] == 0xDA and raw[self.hook_probe + 1] == self.hook_seg):
            return 'before R1 (no stamp)'
        return None

    def detect(self, raw):
        if len(raw) != self.size:
            return False, 'Not a 512 KB file (a full read is required).'
        return self._bx.check_base(bytearray(raw))

    def patch(self, raw):
        d = bytearray(raw)
        log, info = self._bx.patch(d)
        info['log'] = log
        return bytes(d), info

    def xdf(self):
        base = open(self.base_xdf, encoding='utf-8', errors='replace').read()
        return self._mx.build_xdf(base, verbose=False)


class MS43XEngine(Engine):
    id = 'ms43x'
    name = 'MS43X Pedal Map Switch (3 slots, brake + throttle at standstill)'
    ecu = 'BMW Siemens MS43 with MS43X001 custom firmware'
    stamp_off = 0x71470   # build_ms43x.CAL + STAMP_OFF
    hook_probe = 0x2C648  # iga_ron98 hook
    hook_seg = 0x04

    def __init__(self):
        import build_ms43x
        import make_xdf_ms43x
        self._bx = build_ms43x
        self._mx = make_xdf_ms43x
        self.base_xdf = (_find_xdf('ms43x', '512k')
                         or _find_xdf('ms43x001') or _find_xdf('ms43x'))


class MS43XLiveEngine(MS43XEngine):
    """MS43X live: same firmware and map set as the pedal MS43X, but switched
    while driving with the cruise control "+" button. Own patcher
    (build_ms43x_live) and own product stamp 'L'. Detects the same original
    bins as MS43XEngine -> the GUI asks for the variant."""
    id = 'ms43xlive'
    name = 'MS43X Live Map Switch (3 slots, cruise "+" button while driving)'

    def __init__(self):
        import build_ms43x_live
        import make_xdf_ms43x_live
        self._bx = build_ms43x_live
        self._mx = make_xdf_ms43x_live
        # The live variant uses the same base XDF as the MS43X pedal switch.
        self.base_xdf = (_find_xdf('ms43x', 'live') or _find_xdf('ms43x', '512k')
                         or _find_xdf('ms43x001') or _find_xdf('ms43x'))


class MS430069Engine(Engine):
    id = 'ms430069'
    name = 'MS43 430069 Pedal Map Switch (3 slots, brake + throttle at standstill)'
    ecu = 'BMW Siemens MS43 430069 (M54 etc.)'
    stamp_off = 0x72170   # build_pedal.CAL + STAMP_OFF
    hook_probe = 0x2C998  # iga_pu hook (SITE_PU)
    hook_seg = 0x0C

    def __init__(self):
        import build_pedal
        import make_xdf_pedal
        self._bx = build_pedal
        self._mx = make_xdf_pedal
        self.base_xdf = (_find_xdf('430069', 'eng')
                         or _find_xdf('430069', '512k') or _find_xdf('430069'))


CATALOG = {}


def register(engine):
    CATALOG[engine.id] = engine


def get(pid):
    return CATALOG.get(pid)


def all_products():
    return list(CATALOG.values())


def detect_patched(raw):
    """Detect an already patched bin -> (engine, info) or (None, None)."""
    for e in CATALOG.values():
        try:
            info = e.patched_info(raw)
            if info:
                return e, info
        except Exception:
            pass
    return None, None


def detect_products(raw):
    """All engines that detect this bin (MS43X original -> pedal AND live)."""
    out = []
    for e in CATALOG.values():
        try:
            ok, _ = e.detect(raw)
            if ok:
                out.append(e)
        except Exception:
            pass
    return out


def detect_product(raw):
    """First engine that detects this bin, or None."""
    c = detect_products(raw)
    return c[0] if c else None


register(MS43XEngine())
register(MS43XLiveEngine())
register(MS430069Engine())
