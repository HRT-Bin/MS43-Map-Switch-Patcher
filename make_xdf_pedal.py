#!/usr/bin/env python3
"""HRT Performance Map Switch - builds the XDF for the MS43 430069 pedal patch
(switched maps and constants per slot + setup parameters).

    python make_xdf_pedal.py original.xdf MS430069_pedal.xdf

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
import re, sys
import version

MAPS = [('ip_n_min_puc__tco','MS_S1_n_min_puc',0x1400),
        ('ip_n_min_puc__tco','MS_S2_n_min_puc',0x1408),
        ('ip_iga_pu__n__tco','MS_S1_iga_pu',0x1410),
        ('ip_iga_pu__n__tco','MS_S2_iga_pu',0x1428),
        ('ip_iga_puc__n__tco','MS_S1_iga_puc',0x1440),
        ('ip_iga_puc__n__tco','MS_S2_iga_puc',0x1458),
        ('ip_iga_accin_puc__n__tco','MS_S1_iga_accin',0x2140),
        ('ip_iga_accin_puc__n__tco','MS_S2_iga_accin',0x2158),
        # power stage maps (main fuel + ignition)
        ('ip_ti_tco_2_pl_ivvt_1__n__maf','MS_S1_ti_bank1',0x1480),
        ('ip_ti_tco_2_pl_ivvt_1__n__maf','MS_S2_ti_bank1',0x1600),
        ('ip_ti_tco_2_pl_ivvt_2__n__maf','MS_S1_ti_bank2',0x1780),
        ('ip_ti_tco_2_pl_ivvt_2__n__maf','MS_S2_ti_bank2',0x1900),
        ('ip_iga_ron_91_pl_ivvt__n__maf','MS_S1_iga_ron91',0x1A80),
        ('ip_iga_ron_91_pl_ivvt__n__maf','MS_S2_iga_ron91',0x1BC0),
        ('ip_iga_ron_98_pl_ivvt__n__maf','MS_S1_iga_ron98',0x1D00),
        ('ip_iga_ron_98_pl_ivvt__n__maf','MS_S2_iga_ron98',0x1E40),
        # camshaft setpoints on overrun (cam_sp_tco) - 6x6 each, cal slots from 0x2000
        ('ip_cam_sp_tco_1_ex_is__n__maf_iv','MS_S1_cam_tco1_ex',0x2000),
        ('ip_cam_sp_tco_1_ex_is__n__maf_iv','MS_S2_cam_tco1_ex',0x2024),
        ('ip_cam_sp_tco_1_in_is__n__maf_iv','MS_S1_cam_tco1_in',0x2048),
        ('ip_cam_sp_tco_1_in_is__n__maf_iv','MS_S2_cam_tco1_in',0x206C),
        ('ip_cam_sp_tco_2_ex_is__n__maf_iv','MS_S1_cam_tco2_ex',0x2090),
        ('ip_cam_sp_tco_2_ex_is__n__maf_iv','MS_S2_cam_tco2_ex',0x20B4),
        ('ip_cam_sp_tco_2_in_is__n__maf_iv','MS_S1_cam_tco2_in',0x20D8),
        ('ip_cam_sp_tco_2_in_is__n__maf_iv','MS_S2_cam_tco2_in',0x20FC),
        # overrun minimum rpm with A/C on (6x1), cal slots 0x2130/0x2136
        ('ip_n_min_accin_puc__tco','MS_S1_n_min_accin',0x2130),
        ('ip_n_min_accin_puc__tco','MS_S2_n_min_accin',0x2136)]

# name, addr, size(bits), equation, unit, desc
PARAMS = [('MS_arm_ticks',0x1470,16,'0.01*X','s','Brake hold time to arm (10 ms ticks)'),
          ('MS_idle_timeout',0x1472,16,'0.01*X','s','Auto-exit timeout after inactivity'),
          ('MS_pedal_hi',0x1474,16,'0.001831055*X','PVS','Throttle pedal high threshold (press detected)'),
          ('MS_pedal_lo',0x1476,16,'0.001831055*X','PVS','Throttle pedal low threshold (release detected)'),
          ('MS_fb_rpm_stage0',0x147A,16,'1.0*X','rpm','Needle feedback stage 0 (stock)'),
          ('MS_fb_rpm_stage1',0x147C,16,'1.0*X','rpm','Needle feedback stage 1'),
          ('MS_fb_rpm_stage2',0x147E,16,'1.0*X','rpm','Needle feedback stage 2'),
          # --- constant switch (slot tables, upd_const fills the shadow) ---
          # c_n_max_hys / c_n_max_hys_max: rev limiter hysteresis (32 rpm/bit).
          # c_t_puc_deacc_vs: delay of the overrun fuel cut when stationary.
          ('MS_S0_n_max_hys',0x2120,8,'32.0*X','rpm','[MAP SWITCH - STAGE 0 (Stock)] c_n_max_hys - Rev limiter hysteresis.'),
          ('MS_S1_n_max_hys',0x2121,8,'32.0*X','rpm','[MAP SWITCH - STAGE 1] c_n_max_hys - Rev limiter hysteresis.'),
          ('MS_S2_n_max_hys',0x2122,8,'32.0*X','rpm','[MAP SWITCH - STAGE 2] c_n_max_hys - Rev limiter hysteresis.'),
          ('MS_S0_n_max_hys_max',0x2124,8,'32.0*X','rpm','[MAP SWITCH - STAGE 0 (Stock)] c_n_max_hys_max - Rev limiter hysteresis max.'),
          ('MS_S1_n_max_hys_max',0x2125,8,'32.0*X','rpm','[MAP SWITCH - STAGE 1] c_n_max_hys_max - Rev limiter hysteresis max.'),
          ('MS_S2_n_max_hys_max',0x2126,8,'32.0*X','rpm','[MAP SWITCH - STAGE 2] c_n_max_hys_max - Rev limiter hysteresis max.'),
          ('MS_S0_t_puc_deacc_vs',0x2128,16,'0.00017066667*X','s','[MAP SWITCH - STAGE 0 (Stock)] c_t_puc_deacc_vs - Delay before trailing-throttle fuel cut when stationary.'),
          ('MS_S1_t_puc_deacc_vs',0x212A,16,'0.00017066667*X','s','[MAP SWITCH - STAGE 1] c_t_puc_deacc_vs - Delay before trailing-throttle fuel cut when stationary.'),
          ('MS_S2_t_puc_deacc_vs',0x212C,16,'0.00017066667*X','s','[MAP SWITCH - STAGE 2] c_t_puc_deacc_vs - Delay before trailing-throttle fuel cut when stationary.')]

# Four categories as on the MS43X: Slot 1 (Stock) / Slot 2 (Stage 1) /
# Slot 3 (Stage 2) / Setup.  (slot_nr, index 0xF?, category id = index+1, stage, name)
SLOTS = [(1, 0xF4, 245, 0, 'Slot 1 (Stock)'),
         (2, 0xF5, 246, 1, 'Slot 2 (Stage 1)'),
         (3, 0xF6, 247, 2, 'Slot 3 (Stage 2)')]
CAT_SETUP_IDX, CAT_SETUP = 0xF7, 248

CONST='''  <XDFCONSTANT uniqueid="0x%X" vislevel="1" flags="0xC">
    <title>%s</title>
    <description>%s</description>
    <CATEGORYMEM index="0" category="%d"/>
    <EMBEDDEDDATA mmedtypeflags="0x02" mmedaddress="0x%X" mmedelementsizebits="%d" mmedmajorstridebits="0" mmedminorstridebits="0"/>
    <units>%s</units>
    <decimalpl>2</decimalpl><datatype>0</datatype><unittype>0</unittype><DALINK index="0"/>
    <MATH equation="%s"><VAR id="X"/></MATH>
  </XDFCONSTANT>
'''


def extract(xml,title):
    m=re.search(r'( *<XDFTABLE\b[^>]*>\s*<title>'+re.escape(title)+r'</title>.*?</XDFTABLE>\n)',xml,re.S)
    if not m: sys.exit('not found: '+title)
    return m.group(1)


# stock constants whose read sites are redirected to the map switch
# (the firmware no longer reads the original address): title, address, replacement
DISABLED = [('c_n_max_hys',      0x0BFD, 'MS_S0_n_max_hys'),
            ('c_n_max_hys_max',  0x0BFF, 'MS_S0_n_max_hys_max'),
            ('c_t_puc_deacc_vs', 0x08F2, 'MS_S0_t_puc_deacc_vs')]

def mark_disabled(xml):
    n=0
    for title,addr,ref in DISABLED:
        pat=re.compile(r'<XDFCONSTANT\b(?:(?!</XDFCONSTANT>).)*?<title>'+re.escape(title)+
                       r'</title>(?:(?!</XDFCONSTANT>).)*?</XDFCONSTANT>',re.S)
        def fix(m):
            nonlocal n
            blk=m.group(0)
            a=re.search(r'mmedaddress="(0x[0-9A-Fa-f]+)"',blk)
            if not a or int(a.group(1),16)!=addr: return blk
            n+=1
            blk=blk.replace('<title>%s</title>'%title,
                            '<title>%s [DISABLED -> MAP SWITCH %s]</title>'%(title,ref),1)
            note=('[DISABLED BY MAP SWITCH] The firmware no longer reads this address. '
                  'Edit it per slot in the MAP SWITCH - Slot 1 (Stock) / Slot 2 (Stage 1) / '
                  'Slot 3 (Stage 2) categories instead. Changes here have NO effect.')
            if '<description>' in blk:
                blk=re.sub(r'<description>(.*?)</description>',
                           lambda d:'<description>%s Original: %s</description>'%(note,d.group(1)),
                           blk,count=1,flags=re.S)
            else:
                blk=blk.replace('</title>','</title>\n    <description>%s</description>'%note,1)
            return blk
        xml=pat.sub(fix,xml)
    return xml,n

def mark_switched_maps(xml):
    """Marks the stock tables of the switched maps (only active at stage 0,
    stage 1/2 = MS_S1_/MS_S2_ copies). Only the stock table (the first one with
    the title = the one that is copied) is touched."""
    n=0
    refs={}
    for src,name,addr in MAPS:
        refs.setdefault(src,[]).append(name)
    for src,names in refs.items():
        blk=extract(xml,src)
        title_new='<title>%s [MAP SWITCH - stage 0 only]</title>'%src
        note=('[MAP SWITCH] This map is switched. This original is ONLY used at stage 0 (stock) '
              'and is the same data as MAP SWITCH - Slot 1 (Stock). For Slot 2/3 edit the '
              'copies in the MAP SWITCH - Slot 2 (Stage 1) / Slot 3 (Stage 2) categories. '
              'Axes are shared by all stages.')
        nb=blk.replace('<title>%s</title>'%src,title_new,1)
        if '<description>' in nb:
            nb=re.sub(r'<description>(.*?)</description>',
                      lambda d:'<description>%s Original: %s</description>'%(note,d.group(1)),
                      nb,count=1,flags=re.S)
        else:
            nb=nb.replace('</title>','</title>\n    <description>%s</description>'%note,1)
        xml=xml.replace(blk,nb,1); n+=1
    return xml,n

FUNC={'ip_n_min_puc__tco':'Min RPM for trailing-throttle fuel cut-off (pops: cut later)',
      'ip_iga_pu__n__tco':'Ignition advance on overrun (pops)',
      'ip_iga_puc__n__tco':'Ignition advance on overrun with fuel cut-off (pops)',
      'ip_iga_accin_puc__n__tco':'Ignition advance on overrun with fuel cut-off, A/C on (pops)',
      'ip_ti_tco_2_pl_ivvt_1__n__maf':'Injection time bank 1 part load (power stage)',
      'ip_ti_tco_2_pl_ivvt_2__n__maf':'Injection time bank 2 part load (power stage)',
      'ip_iga_ron_91_pl_ivvt__n__maf':'Ignition advance RON91 part load (power stage)',
      'ip_iga_ron_98_pl_ivvt__n__maf':'Ignition advance RON98 part load (power stage)',
      'ip_cam_sp_tco_1_ex_is__n__maf_iv':'Camshaft setpoint overrun exhaust (set 1)',
      'ip_cam_sp_tco_1_in_is__n__maf_iv':'Camshaft setpoint overrun intake (set 1)',
      'ip_cam_sp_tco_2_ex_is__n__maf_iv':'Camshaft setpoint overrun exhaust (set 2)',
      'ip_cam_sp_tco_2_in_is__n__maf_iv':'Camshaft setpoint overrun intake (set 2)',
      'ip_n_min_accin_puc__tco':'Min RPM for trailing-throttle fuel cut-off, A/C on (pops: cut later)'}

# short description of the constants switched per slot (derived from PARAMS).
CDESC={'n_max_hys':'c_n_max_hys - Rev limiter hysteresis',
       'n_max_hys_max':'c_n_max_hys_max - Rev limiter hysteresis max',
       't_puc_deacc_vs':'c_t_puc_deacc_vs - Delay before trailing-throttle fuel cut when stationary'}
CDESC_ORDER=['n_max_hys','n_max_hys_max','t_puc_deacc_vs']


def emit_map(xml, src, addr, title, cat, desc, uid):
    """Clone the stock table `src`: new title/data location/category/description,
    own uniqueid. Axes stay (all stages share the axes)."""
    blk=extract(xml,src).replace('<title>%s</title>'%src,'<title>%s</title>'%title,1)
    az=list(re.finditer(r'mmedaddress="0x[0-9A-Fa-f]+"',blk))[-1]
    blk=blk[:az.start()]+'mmedaddress="0x%X"'%addr+blk[az.end():]
    blk=re.sub(r'(<XDFTABLE\b[^>]*?uniqueid=")0x[0-9A-Fa-f]+(")',lambda m:m.group(1)+'0x%X'%uid+m.group(2),blk,count=1)
    blk=re.sub(r'(<CATEGORYMEM[^>]*category=")\d+(")',r'\g<1>%d\g<2>'%cat,blk,count=1)
    if '<description>' in blk:
        blk=re.sub(r'<description>.*?</description>','<description>%s</description>'%desc,blk,count=1,flags=re.S)
    else:
        blk=re.sub(r'(</title>)',r'\1\n    <description>%s</description>'%desc,blk,count=1)
    return blk


def build_xdf(xml, verbose=True):
    """Builds the map switch XDF from a base XDF (ENG_512K), ordered by SLOTS
    (Slot 1 Stock / Slot 2 Stage 1 / Slot 3 Stage 2 / Setup) as on the MS43X.
    Returns the XDF text."""
    used={int(u,16) for u in re.findall(r'uniqueid="(0x[0-9A-Fa-f]+)"',xml)}
    nxt=[max(used)+0x100]
    def newid():
        nxt[0]+=1; return nxt[0]-1
    def _p(*a):
        if verbose: print(*a)

    # --- map switch maps: data locations of the 3 stages per src ---
    # stage 0 = original data location (from the base XDF), 1/2 = MS_S1_/MS_S2_ copies.
    mapdef={}
    for i,(src,name,addr) in enumerate(MAPS):
        d=mapdef.setdefault(src,{'order':i})
        if '_S1_' in name: d['s1']=addr; d['base']=name.split('_S1_',1)[1]
        else: d['s2']=addr; d['base']=name.split('_S2_',1)[1]
    for src,d in mapdef.items():
        d['s0']=int(re.findall(r'mmedaddress="(0x[0-9A-Fa-f]+)"',extract(xml,src))[-1],16)
    map_order=sorted(mapdef,key=lambda s:mapdef[s]['order'])

    # --- switched constants per stage (from PARAMS) ---
    constsw={}      # base -> {stage: (addr,bits,eq,unit)}
    for name,addr,bits,eq,unit,desc in PARAMS:
        m=re.match(r'MS_S(\d)_(.+)',name)
        if m: constsw.setdefault(m.group(2),{})[int(m.group(1))]=(addr,bits,eq,unit)

    blocks=[]
    # ---- per slot: maps + switched constants ----
    for slot,cidx,cat,stage,sname in SLOTS:
        _p('=== MAP SWITCH - %s (category %d) ==='%(sname,cat))
        for src in map_order:
            d=mapdef[src]
            addr={0:d['s0'],1:d.get('s1'),2:d.get('s2')}[stage]
            title='MS_S%d_%s'%(stage,d['base'])
            tag=' = stock' if stage==0 else ''
            desc='[MAP SWITCH %s] %s%s.'%(sname,FUNC[src],tag)
            blocks.append(emit_map(xml,src,addr,title,cat,desc,newid()))
            _p('   %-22s @%04X'%(title,addr))
        for base in CDESC_ORDER:
            addr,bits,eq,unit=constsw[base][stage]
            title='MS_S%d_%s'%(stage,base)
            tag=' = stock' if stage==0 else ''
            desc='[MAP SWITCH %s] %s%s.'%(sname,CDESC[base],tag)
            blocks.append(CONST%(newid(),title,desc,cat,addr,bits,unit,eq))
            _p('   %-22s @%04X'%(title,addr))

    # ---- setup: control/needle parameters + release ----
    _p('=== MAP SWITCH - Setup (category %d) ==='%CAT_SETUP)
    for name,addr,bits,eq,unit,desc in PARAMS:
        if re.match(r'MS_S\d_',name):          # switched constants -> listed per slot
            continue
        blocks.append(CONST%(newid(),name,desc,CAT_SETUP,addr,bits,unit,eq))
        _p('   %-22s @%04X'%(name,addr))
    blocks.append(CONST%(newid(),'MS_release','Map Switch release flashed in THIS bin (1 = R1, 2 = R2 ...). Read-only info, written by the patch tool. 65535 = bin not patched or patched before R1.',CAT_SETUP,0x2174,16,'','X'))
    _p('   %-22s @%04X (release info)'%('MS_release',0x2174))

    # ---- mark the stock entries ----
    xml,ndis=mark_disabled(xml)
    _p('  %d disabled stock constants marked'%ndis)
    xml,nsw=mark_switched_maps(xml)
    _p('  %d switched stock maps marked'%nsw)

    # ---- four categories into the header (order = tree) ----
    cat_re=re.compile(r'    <CATEGORY index="0x[0-9A-Fa-f]+" name="[^"]*"\s*/>\n')
    last=list(cat_re.finditer(xml))[-1]
    cats=''
    for slot,cidx,cat,stage,sname in SLOTS:
        cats+='    <CATEGORY index="0x%X" name="MAP SWITCH - %s"/>\n'%(cidx,sname)
    cats+='    <CATEGORY index="0x%X" name="MAP SWITCH - %s"/>\n'%(
        CAT_SETUP_IDX,'Setup')
    xml=xml[:last.end()]+cats+xml[last.end():]
    xml=re.sub(r'<deftitle>([^<]*)</deftitle>',
               lambda m:'<deftitle>%s %s %s</deftitle>'%(m.group(1),version.PRODUCT,version.TAG),xml,count=1)
    xml=re.sub(r'(<XDFHEADER>.*?<description>)',
               lambda m:m.group(1)+version.xdf_banner(),xml,count=1,flags=re.S)
    return xml.replace('</XDFFORMAT>',''.join(blocks)+'</XDFFORMAT>')


def main():
    pos=[a for a in sys.argv[1:] if not a.startswith('--')]
    inp,outp=pos[0],pos[1]
    xml=open(inp,encoding='utf-8').read()
    out=build_xdf(xml,verbose=True)
    open(outp,'w',encoding='utf-8').write(out)
    print('--- written: %s'%outp)


if __name__=='__main__':
    main()
