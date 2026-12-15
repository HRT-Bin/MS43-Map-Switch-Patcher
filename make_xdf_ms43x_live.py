#!/usr/bin/env python3
"""HRT Performance Map Switch - builds the MS43X XDF for the LIVE map switch
   (R1.2), ordered by SLOTS: under "MAP SWITCH" three slot categories (Slot 1 =
   stock/stage 0, Slot 2 = stage 1, Slot 3 = stage 2) + a setup category.
   Every slot lists ALL parameters with their stock name, in the same order as
   the stock XDF. Addresses come from build_ms43x_live.py.

   Difference to the pedal build: the live cal layout has its own setup
   parameters (MENUOPEN/MENUTMO/CONFIRMHOLD/MILMASK/PEDLIFT) for the menu on the
   cruise control "+" button. The switched maps/constants (incl. the R1.2 NLS
   slot tables) are the same as in the pedal switch.

   python make_xdf_ms43x_live.py MS43X_512K.xdf out.xdf

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
import re, sys
import build_ms43x_live as bx
import version

# Slot -> (category index in the header, category number=index+1, internal stage, name)
SLOTS = [(1, 0xF4, 245, 0, 'Slot 1 (Stock)'),
         (2, 0xF5, 246, 1, 'Slot 2 (Stage 1)'),
         (3, 0xF6, 247, 2, 'Slot 3 (Stage 2)')]
CAT_SETUP_IDX, CAT_SETUP = 0xF7, 248

# map short name -> original XDF title
SRCTITLE = {
    'iga_ron98': 'ip_iga_ron98_pl__n__maf',
    'iga_e85':   'ip_iga_e85_pl__n__maf',
    'af_target': 'ip_af_target_ron98__maf__n',
    'af_e85':    'ip_af_target_e85__maf__n',
    'cam_ex':    'ip_cam_sp_ron98_ex_is__n__maf_ivvt',
    'cam_in':    'ip_cam_sp_ron98_in_is__n__maf_ivvt',
    'iga_min_puc':'ip_iga_min_puc__n',
    'ti_fac':    'ip_ti_fac_ti__ti',
    'bc_mreq98': 'ip_bc_map_req_ron98__gear__n',
    'bc_mreqE85':'ip_bc_map_req_e85__gear__n',
    'bc_pilot':  'ip_bc_pwm_pilot__map_req__n',
    'bc_fixpwm': 'ip_bc_fixed_pwm__n',
    'n_sp_is':          'ip_n_sp_is__tco',
    'dri_n_sp_is':      'ip_dri_n_sp_is__tco',
    'acin_n_sp_is':     'ip_acin_n_sp_is__tco',
    'dri_acin_n_sp_is': 'ip_dri_acin_n_sp_is__tco',
    'n_min_puc':        'ip_n_min_puc__tco',
    'n_min_accin_puc':  'ip_n_min_accin_puc__tco',
}
FUNC = {
    'iga_ron98': 'Ignition angle RON98 part/full load',
    'iga_e85':   'Ignition angle E85 part/full load',
    'af_target': 'AFR target RON98',
    'af_e85':    'AFR target E85',
    'cam_ex':    'VANOS target exhaust (RON98)',
    'cam_in':    'VANOS target intake (RON98)',
    'iga_min_puc':'Min ignition advance during trailing-throttle fuel cut-off',
    'ti_fac':    'Injector correction over injection time',
    'bc_mreq98': 'Target boost / MAP request RON98 by gear',
    'bc_mreqE85':'Target boost / MAP request E85 by gear',
    'bc_pilot':  'Boost pilot PWM (feed-forward) over MAP request/n',
    'bc_fixpwm': 'Boost open-loop / fixed PWM over n',
    'n_sp_is':          'Idle target speed',
    'dri_n_sp_is':      'Idle target speed, driving',
    'acin_n_sp_is':     'Idle target speed with A/C',
    'dri_acin_n_sp_is': 'Idle target speed, driving + A/C',
    'n_min_puc':        'Overrun fuel cut-off RPM (pops)',
    'n_min_accin_puc':  'Anti-lag overrun fuel cut-off RPM',
}
# Constants: short name -> (full c_ title, unit, MATH, description)
CONST_META = {
    'hys':       ('c_n_max_hys',        'rpm',    '32.0*X',       'Rev limiter hysteresis'),
    'hysmax':    ('c_n_max_hys_max',    'rpm',    '32.0*X',       'Rev limiter hysteresis max'),
    'lc_iga98':  ('c_lc_iga_ofs_ron98', 'degCRK', '0.375*X-48.0', 'Launch control ignition offset RON98'),
    'lc_igaE85': ('c_lc_iga_ofs_e85',   'degCRK', '0.375*X-48.0', 'Launch control ignition offset E85'),
    'ral_iga98': ('c_ral_iga_ofs_ron98','degCRK', '0.375*X-48.0', 'Rolling anti-lag ignition offset RON98'),
    'ral_igaE85':('c_ral_iga_ofs_e85',  'degCRK', '0.375*X-48.0', 'Rolling anti-lag ignition offset E85'),
    'conf_lc':   ('c_conf_lc',          '',       'X',            'Launch control config (0=off, 1=on, 2=on when cruise LED active)'),
    'conf_nls':  ('c_conf_nls',         '',       'X',            'No lift shift config (0=off, 1=on)'),
    'nls_vsmin':   ('c_nls_vs_min',         'km/h',   'X',            'No lift shift: minimum vehicle speed for activation'),
    'nls_pvsmin':  ('c_nls_pvs_min',        'degPVS', '0.46875*X',    'No lift shift: minimum pedal position for activation'),
    'nls_actnmax': ('c_nls_act_ofs_n_max',  'rpm',    '32.0*X-4096',  'No lift shift: rev limiter setpoint offset at activation'),
    'nls_igaE85':  ('c_nls_iga_ofs_e85',    'degCRK', '0.375*X-48.0', 'No lift shift ignition offset E85'),
    'nls_iga98':   ('c_nls_iga_ofs_ron98',  'degCRK', '0.375*X-48.0', 'No lift shift ignition offset RON98'),
    'nls_afE85':   ('c_nls_af_target_e85',  'a/f',    '0.1*X',        'No lift shift AFR target E85'),
    'nls_af98':    ('c_nls_af_target_ron98','a/f',    '0.1*X',        'No lift shift AFR target RON98'),
    'lc_nmax':   ('c_lc_n_max',         'rpm',    '32*X',         'Launch control max engine speed (RPM limit)'),
    'lc_af98':   ('c_lc_af_target_ron98','a/f',   '0.1*X',        'Launch control AFR target RON98'),
    'lc_afE85':  ('c_lc_af_target_e85', 'a/f',    '0.1*X',        'Launch control AFR target E85'),
    'ob_thr98':    ('c_ob_thr_ron98',     'kPa', '2.1227901184*X', 'Overboost threshold RON98'),
    'ob_thrhys98': ('c_ob_thr_hys_ron98', 'kPa', '2.1227901184*X', 'Overboost threshold hysteresis RON98'),
    'scr98':       ('c_bc_scr_req_ofs_ron98','kPa','2.1227901184*X','Scramble boost request offset RON98'),
    'scrE85':      ('c_bc_scr_req_ofs_e85', 'kPa', '2.1227901184*X', 'Scramble boost request offset E85'),
    'ob_thrE85':    ('c_ob_thr_e85',     'kPa', '2.1227901184*X', 'Overboost threshold E85'),
    'ob_thrhysE85': ('c_ob_thr_hys_e85', 'kPa', '2.1227901184*X', 'Overboost threshold hysteresis E85'),
}

CONST_SCALAR = '''  <XDFCONSTANT uniqueid="0x%X" flags="0xC">
    <title>%s</title><description>%s</description>
    <CATEGORYMEM index="0" category="%d"/>
    <EMBEDDEDDATA mmedtypeflags="0x02" mmedaddress="0x%X" mmedelementsizebits="%d" mmedmajorstridebits="0" mmedminorstridebits="0"/>
    <units>%s</units><decimalpl>0</decimalpl><datatype>0</datatype><unittype>0</unittype><DALINK index="0"/>
    <MATH equation="%s"><VAR id="X"/></MATH>
  </XDFCONSTANT>
'''


def extract(xml, title):
    m = re.search(r'( *<XDFTABLE\b(?:(?!</XDFTABLE>).)*?<title>' + re.escape(title)
                  + r'</title>(?:(?!</XDFTABLE>).)*?</XDFTABLE>\n?)', xml, re.S)
    if not m:
        sys.exit('not found: ' + title)
    return m.group(1)


def const_clone(xml, title, addr, cat, desc, uid):
    """Clones the stock constant 'title' (XDFCONSTANT), points the address to
    'addr', sets category/uniqueid/description. Inherits rangehigh/rangelow/MATH/
    units/decimalpl etc. exactly from stock. None if stock does not know it."""
    m = re.search(r'<XDFCONSTANT\b(?:(?!</XDFCONSTANT>).)*?<title>' + re.escape(title)
                  + r'</title>(?:(?!</XDFCONSTANT>).)*?</XDFCONSTANT>', xml, re.S)
    if not m:
        return None
    blk = m.group(0)
    blk = re.sub(r'mmedaddress="0x[0-9A-Fa-f]+"', 'mmedaddress="0x%X"' % addr, blk, count=1)
    blk = re.sub(r'(<XDFCONSTANT\b[^>]*?uniqueid=")0x[0-9A-Fa-f]+(")',
                 lambda mm: mm.group(1) + '0x%X' % uid + mm.group(2), blk, count=1)
    blk = re.sub(r'(<CATEGORYMEM[^>]*index="0"[^>]*category=")\d+(")',
                 r'\g<1>%d\g<2>' % cat, blk, count=1)
    if '<description>' in blk:
        blk = re.sub(r'<description>.*?</description>',
                     '<description>%s</description>' % desc, blk, count=1, flags=re.S)
    else:
        blk = re.sub(r'(</title>)', r'\1\n    <description>%s</description>' % desc,
                     blk, count=1)
    return blk


def map_table(xml, src, addr, cat, desc, uid):
    """Clones the stock table 'src', keeps the stock name, points the z axis
    to 'addr' and sets category + new uniqueid + description."""
    blk = extract(xml, src)
    az = list(re.finditer(r'mmedaddress="0x[0-9A-Fa-f]+"', blk))[-1]  # last = z axis
    blk = blk[:az.start()] + 'mmedaddress="0x%X"' % addr + blk[az.end():]
    blk = re.sub(r'(<XDFTABLE\b[^>]*?uniqueid=")0x[0-9A-Fa-f]+(")',
                 lambda m: m.group(1) + '0x%X' % uid + m.group(2), blk, count=1)
    # category (replace the first CATEGORYMEM)
    blk = re.sub(r'(<CATEGORYMEM[^>]*index="0"[^>]*category=")\d+(")',
                 r'\g<1>%d\g<2>' % cat, blk, count=1)
    if '<description>' in blk:
        blk = re.sub(r'<description>.*?</description>',
                     '<description>%s</description>' % desc, blk, count=1, flags=re.S)
    else:
        blk = re.sub(r'(</title>)', r'\1\n    <description>%s</description>' % desc, blk, count=1)
    return blk


def mark_disabled(xml, titles_addr, slotname):
    """Renames the stock entries of the redirected constants (the firmware no
    longer reads their address) and points to the map switch slot. Only entries
    with the original address are touched - the slot copies stay unchanged."""
    n = 0
    for title, addr in titles_addr:
        pat = re.compile(r'<XDFCONSTANT\b(?:(?!</XDFCONSTANT>).)*?<title>' + re.escape(title)
                         + r'</title>(?:(?!</XDFCONSTANT>).)*?</XDFCONSTANT>', re.S)
        def fix(m):
            nonlocal n
            blk = m.group(0)
            a = re.search(r'mmedaddress="(0x[0-9A-Fa-f]+)"', blk)
            if not a or int(a.group(1), 16) != addr:
                return blk
            n += 1
            ref = 'MAP SWITCH - %s -> %s' % (slotname, title)
            blk = blk.replace('<title>%s</title>' % title,
                              '<title>%s [DISABLED -> MAP SWITCH Slot 1]</title>' % title, 1)
            note = ('[DISABLED BY MAP SWITCH] The firmware no longer reads this address. '
                    'Edit "%s" instead (Slot 1 = Stock/stage 0, Slot 2/3 = Stage 1/2). '
                    'Changes here have NO effect.' % ref)
            if '<description>' in blk:
                blk = re.sub(r'<description>(.*?)</description>',
                             lambda d: '<description>%s Original: %s</description>' % (note, d.group(1)),
                             blk, count=1, flags=re.S)
            else:
                blk = blk.replace('</title>', '</title>\n    <description>%s</description>' % note, 1)
            return blk
        xml = pat.sub(fix, xml)
    return xml, n


def mark_switched_maps(xml, titles_addr):
    """Marks the stock tables of the switched maps: they are identical to Slot 1
    and only active at stage 0 (stage 1/2 = Slot 2/3 copies). Only the table
    with the original z address is touched."""
    n = 0
    for title, addr in titles_addr:
        pat = re.compile(r'<XDFTABLE\b(?:(?!</XDFTABLE>).)*?<title>' + re.escape(title)
                         + r'</title>(?:(?!</XDFTABLE>).)*?</XDFTABLE>', re.S)
        def fix(m):
            nonlocal n
            blk = m.group(0)
            a = re.findall(r'mmedaddress="(0x[0-9A-Fa-f]+)"', blk)
            if not a or int(a[-1], 16) != addr:
                return blk
            n += 1
            blk = blk.replace('<title>%s</title>' % title,
                              '<title>%s [MAP SWITCH Slot 1 - stage 0 only]</title>' % title, 1)
            note = ('[MAP SWITCH] This map is switched. It is the same data as '
                    '"MAP SWITCH - Slot 1 (Stock) -> %s" and is ONLY used at stage 0. '
                    'Stage 1/2 use the copies in Slot 2/3 - edit those for stage 1/2. '
                    'Axes are shared by all stages.' % title)
            if '<description>' in blk:
                blk = re.sub(r'<description>(.*?)</description>',
                             lambda d: '<description>%s Original: %s</description>' % (note, d.group(1)),
                             blk, count=1, flags=re.S)
            else:
                blk = blk.replace('</title>', '</title>\n    <description>%s</description>' % note, 1)
            return blk
        xml = pat.sub(fix, xml)
    return xml, n


def build_xdf(xml, verbose=False):
    """Builds the MS43X live map switch XDF from the stock XDF text and returns
    it as a string. Used by the GUI and the CLI."""
    def pr(*a):
        if verbose:
            print(*a)
    used = {int(u, 16) for u in re.findall(r'uniqueid="(0x[0-9A-Fa-f]+)"', xml)}
    nxt = [max(used) + 0x100]

    def newid():
        nxt[0] += 1
        return nxt[0] - 1

    def spos(title):            # stock order = position of the title in the stock XDF
        i = xml.find('<title>%s</title>' % title)
        return i if i >= 0 else 1 << 30

    # ---- build the parameter list (once), 3 stage addresses per parameter ----
    # kind: 'map' (table) / 'const' (scalar). addr[stage] -> address.
    items = []
    for nm, so, sp, sz, sites in bx.MAPS:            # pointer-switched maps
        orig = sp * 0x4000 + so - bx.CAL             # stage 0 = stock data location
        items.append(dict(kind='map', title=SRCTITLE[nm], func=FUNC[nm], order=spos(SRCTITLE[nm]),
                          addr={0: orig, 1: bx.DST[(nm, 1)], 2: bx.DST[(nm, 2)]}))
    for cnm, caloff, ram, csites in bx.CONSTS:       # read-redirect constants
        full, unit, eq, fn = CONST_META[cnm]
        base = bx.CONST_TAB[cnm]
        items.append(dict(kind='const', title=full, func=fn, order=spos(full),
                          unit=unit, eq=eq, addr={st: base + st for st in (0, 1, 2)}))
    items.sort(key=lambda it: it['order'])           # same order as the stock XDF

    blocks = []
    # ---- per slot: all parameters in stock order ----
    for slot, cidx, cat, stage, sname in SLOTS:
        pr('=== %s (category %d) ===' % (sname, cat))
        for it in items:
            addr = it['addr'][stage]
            tag = ' = stock' if stage == 0 else ''
            desc = '[MAP SWITCH %s] %s%s.' % (sname, it['func'], tag)
            if it['kind'] == 'map':
                blocks.append(map_table(xml, it['title'], addr, cat, desc, newid()))
            else:
                blk = const_clone(xml, it['title'], addr, cat, desc, newid())
                if blk is None:   # fallback (stock does not know the constant)
                    blk = CONST_SCALAR % (newid(), it['title'], desc, cat, addr, 8,
                                          it['unit'], it['eq'])
                blocks.append(blk)
            pr('   %-36s @%04X' % (it['title'], addr))

    # ---- setup (not per stage) ----
    # Live build: menu on the cruise control "+" button (with cruise off).
    # ARM/IDLETO/PEDHI/PEDLO come from the shared template and are NOT read by
    # the live switch (no pedal arming) -> marked as reserved. MILMASK is
    # dormant (0 = off); the needle is the feedback.
    PARAM_META = {'ARM': ('MS_arm_ticks', 16, '0.01*X', 's', 'Reserved - not used by the live switch.'),
                  'IDLETO': ('MS_idle_timeout', 16, '0.01*X', 's', 'Reserved - not used by the live switch.'),
                  'PEDHI': ('MS_pedal_hi', 16, '1.0*X', 'pvs(full~100)', 'Reserved - not used by the live switch.'),
                  'PEDLO': ('MS_pedal_lo', 16, '1.0*X', 'pvs(full~100)', 'Reserved - not used by the live switch.'),
                  'CONFIRMHOLD': ('MS_confirm_hold', 16, '0.01*X', 's', 'Hold "+" this long inside the menu to confirm the selected slot.'),
                  'FBR0': ('MS_fb_rpm_stage0', 16, '1.0*X', 'rpm', 'Needle feedback Slot 1 (Stock)'),
                  'FBR1': ('MS_fb_rpm_stage1', 16, '1.0*X', 'rpm', 'Needle feedback Slot 2 (Stage 1)'),
                  'FBR2': ('MS_fb_rpm_stage2', 16, '1.0*X', 'rpm', 'Needle feedback Slot 3 (Stage 2)'),
                  'MILMASK': ('MS_mil_mask', 16, '', 'bitmask', 'Reserved, 0 = off. The needle is the feedback.'),
                  'PEDLIFT': ('MS_pedal_lift', 16, '1.0*X', 'pvs(full~100)', 'Throttle position below which a pending slot change is applied (lift off).'),
                  'MENUOPEN': ('MS_menu_open', 16, '0.01*X', 's', 'Hold "+" this long (cruise off) to open the menu.'),
                  'MENUTMO': ('MS_menu_timeout', 16, '0.01*X', 's', 'Menu inactivity timeout before it closes without applying.')}
    pr('=== Setup (category %d) ===' % CAT_SETUP)
    for key, (off, val) in bx.P.items():
        nm_, bits, eq, unit, d = PARAM_META[key]
        blocks.append(CONST_SCALAR % (newid(), nm_, d, CAT_SETUP, off, bits, unit, eq))
        pr('   %-36s @%04X' % (nm_, off))
    blocks.append(CONST_SCALAR % (newid(), 'MS_release', 'Map Switch release flashed in THIS bin (1 = R1, 2 = R2 ...). Read-only info, written by the patch tool. 65535 = bin not patched or patched before R1.', CAT_SETUP,
                                  bx.STAMP_OFF + 4, 16, '', 'X'))
    pr('   %-36s @%04X' % ('MS_release', bx.STAMP_OFF + 4))

    # ---- mark the stock entries of the redirected constants ----
    # (only AFTER cloning: otherwise the slot copies inherit the note)
    xml, ndis = mark_disabled(xml, [(CONST_META[c][0], off) for c, off, r, st in bx.CONSTS],
                              SLOTS[0][4])
    pr('=== %d disabled stock constants marked -> %s ===' % (ndis, SLOTS[0][4]))
    xml, nsw = mark_switched_maps(xml, [(it['title'], it['addr'][0]) for it in items
                                        if it['kind'] == 'map'])
    pr('=== %d switched stock maps marked (= Slot 1, stage 0 only) ===' % nsw)

    # ---- categories into the header (order = tree order) ----
    cat_re = re.compile(r'    <CATEGORY index="0x[0-9A-Fa-f]+" name="[^"]*"\s*/>\n')
    last = list(cat_re.finditer(xml))[-1]
    cats = ''
    for slot, cidx, cat, stage, sname in SLOTS:
        cats += '    <CATEGORY index="0x%X" name="MAP SWITCH - %s"/>\n' % (cidx, sname)
    cats += '    <CATEGORY index="0x%X" name="MAP SWITCH - %s"/>\n' % (
        CAT_SETUP_IDX, 'Setup')
    xml = xml[:last.end()] + cats + xml[last.end():]
    # release + branding into the XDF header (title + description)
    xml = re.sub(r'<deftitle>([^<]*)</deftitle>',
                 lambda m: '<deftitle>%s %s (Live) %s</deftitle>' % (m.group(1), version.PRODUCT, version.TAG), xml, count=1)
    xml = re.sub(r'(<XDFHEADER>.*?<description>)',
                 lambda m: m.group(1) + version.xdf_banner('Live'),
                 xml, count=1, flags=re.S)
    return xml.replace('</XDFFORMAT>', ''.join(blocks) + '</XDFFORMAT>')


def main():
    pos = [a for a in sys.argv[1:] if not a.startswith('--')]
    xml = open(pos[0], encoding='utf-8', errors='replace').read()
    out = build_xdf(xml, verbose=True)
    open(pos[1], 'w', encoding='utf-8').write(out)
    print('--- written: %s' % pos[1])


if __name__ == '__main__':
    main()
