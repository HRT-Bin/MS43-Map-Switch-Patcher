# -*- mode: python ; coding: utf-8 -*-
# HRT Performance Map Switch Patcher - PyInstaller spec (build with build_exe.bat)
from PyInstaller.utils.hooks import collect_all

datas = [('Siemens_MS43_MS43X001_512K.xdf', '.'),
         ('Siemens_MS43_MS430069_ENG_512K.xdf', '.'),
         ('assets/hrt_logo.png', 'assets'),
         ('assets/hrt.ico', 'assets')]
binaries = []
hiddenimports = ['engines', 'version', 'asm166',
                 'build_ms43x', 'make_xdf_ms43x',
                 'build_ms43x_live', 'make_xdf_ms43x_live',
                 'build_pedal', 'make_xdf_pedal']
try:
    tmp_ret = collect_all('tkinterdnd2')
    datas += tmp_ret[0]; binaries += tmp_ret[1]; hiddenimports += tmp_ret[2]
except Exception:
    pass  # builds without drag & drop if tkinterdnd2 is missing

a = Analysis(
    ['patcher_gui.py'],
    pathex=[],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='MapSwitch_Patcher',
    icon='assets/hrt.ico',
    version='file_version_info.txt',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
