<p align="center">
  <img src="assets/hrt_logo.png" alt="HRT Performance" height="44">
</p>

# HRT Performance Map Switch

**A free, open-source 3-slot map switch for BMW Siemens MS43 ECUs**, made by
[HRT Performance](https://hrtperformance-ulm.de).

Drop in an original 512 KB full read, and the patcher adds three switchable
map slots to the firmware. It also writes a matching XDF for TunerPro.
Slot 1 is your current tune, and slots 2 and 3 are copies you can tune
separately. You switch between them from the driver's seat, and the tacho
needle shows the active slot.

| Variant | ECU / firmware | How you switch |
|---|---|---|
| **MS43X Pedal** | MS43 with **MS43X001** custom firmware | At standstill with the engine off, using brake + throttle |
| **MS43X Live** | MS43 with **MS43X001** custom firmware | While driving, using the cruise control **"+"** button (cruise off) |
| **430069 Pedal** | MS43 stock software **430069** | At standstill with the engine off, using brake + throttle |

The patcher detects the ECU automatically. On MS43X001 it asks whether you
want the pedal or the live variant.

---

## Download & run

**Windows exe:** download `MapSwitch_Patcher.exe` from the
[Releases](../../releases) page and run it. No installation is needed.

**From source** (any OS with Python 3.11 or newer):

```
pip install -r requirements.txt     # optional, only for drag & drop
python patcher_gui.py
```

On Windows you can also double-click `MapSwitch_Patcher.bat`.

## Usage

1. Make a **full read** (512 KB) of the ECU, including the boot sector.
2. Drag the original `.bin` into the window, or click the drop zone to choose it.
3. Check the detected ECU. On MS43X001, choose **Pedal** or **Live**.
4. Click **Patch & save**. The patcher writes the following files:
   - `<name>_<ECU>_R1.2_MAPSWITCH.bin`, the patched firmware
   - `<name>_<ECU>_R1.2.xdf`, the XDF for TunerPro with the categories
     *MAP SWITCH - Slot 1/2/3* and *Setup*
5. Tune Slot 2 and Slot 3 in TunerPro. Slot 1 = the stock maps.
6. **Correct the checksum** (e.g. with the MS4x tool), **then** flash.

> **Have a recovery path (bootmode/BDM) ready before you flash anything.**
> Always test a new file on the bench first.

Bins that are already patched are detected and rejected, so always start
from an unpatched original read.

## Switching slots in the car

The tacho needle shows the selected slot: **1000 rpm = Slot 1, 2000 rpm =
Slot 2, 3000 rpm = Slot 3**.

**Pedal variant (MS43X and 430069):** ignition on, engine off, car stationary.
1. Hold the brake pedal for about 5 s. The needle jumps to the current slot.
2. Release the brake, then press the throttle and release it again. Each
   press moves to the next slot (1 → 2 → 3 → 1).
3. Press the brake to confirm. If you press nothing for 30 s, the menu closes.

**Live variant (MS43X):** cruise control must be **off**.
1. Hold **"+"** for about 2 s to open the menu. The needle shows the current slot.
2. Tap **"+"** or **"-"** to choose a slot.
3. Hold **"+"** for about 1 s to confirm. The new slot is applied as soon as
   you lift off the throttle (pedal below about 50 %), so there is no load step.
4. If you press nothing for 5 s, the menu closes **without** changing anything.

Holding "-" still triggers rolling anti-lag, and "I/O" still triggers launch
control, as before.

The timings and thresholds are in the *MAP SWITCH - Setup* category of the
XDF.

## What gets switched

- **MS43X (pedal + live):** 18 maps, including ignition RON98/E85, AFR targets,
  VANOS, boost targets and PWM, idle targets and overrun cut-off. There are
  also 24 constants: rev limiter hysteresis, launch control, rolling anti-lag,
  no-lift-shift (fully per slot), overboost and scramble boost.
- **430069:** 13 maps (main fuel per bank, ignition RON91/98, overrun/pops
  ignition, overrun cam targets, overrun cut-off rpm) and 3 constants.

The stock entries of switched maps are marked in the XDF. Disabled constants
are renamed `[DISABLED -> MAP SWITCH ...]`, so you always know which entry
the firmware really reads.

## Command line

Each patcher also runs on its own:

```
python build_ms43x.py       original.bin out.bin
python build_ms43x_live.py  original.bin out.bin
python build_pedal.py       original.bin out.bin     # MS43 430069
python make_xdf_ms43x.py    Siemens_MS43_MS43X001_512K.xdf out.xdf
python make_xdf_ms43x_live.py Siemens_MS43_MS43X001_512K.xdf out.xdf
python make_xdf_pedal.py    Siemens_MS43_MS430069_ENG_512K.xdf out.xdf
```

## Building the exe

```
pip install pyinstaller tkinterdnd2
build_exe.bat
```

The result is `dist\MapSwitch_Patcher.exe`.

## Project layout

| File | Purpose |
|---|---|
| `patcher_gui.py` | GUI (Tkinter) |
| `engines.py` | Product registry: detection, patching, XDF per ECU |
| `build_ms43x.py`, `build_ms43x_live.py`, `build_pedal.py` | Firmware patchers (C166 code + hooks) |
| `make_xdf_*.py` | XDF generators |
| `asm166.py` | Minimal C166/C167 assembler |
| `version.py` | Release number, branding, bin stamp |
| `Siemens_MS43_*.xdf` | Base XDFs (MS4x Dev Team) |

## Need a tune?

The patcher gives you the slots, but the maps in Slot 2 and 3 still need to be
tuned. **HRT Performance** can tune the slots for your car for a fee. Get in
touch at [hrtperformance-ulm.de](https://hrtperformance-ulm.de).

## Credits

- Map switch, patchers and GUI: **HRT Performance**
- Base XDFs and the MS43X custom firmware: **MS4x Dev Team** and the MS4x community
- XDFs are made for [TunerPro](https://www.tunerpro.net)

## License & disclaimer

Released under the [GNU GPL-3.0](LICENSE) with additional terms, see
[NOTICE.md](NOTICE.md) - (c) 2026 HRT Performance.

In short: you are free to use, study and modify it. If you fork, modify or
re-release it, you must publish your **complete source code** under the same
license, **credit this project** (link to
https://github.com/HRT-Bin/MS43-Map-Switch-Patcher) and mark your version as
modified. The base XDFs come from the MS4x community project and keep their
original authorship.

This software modifies engine control unit firmware. **Use it at your own
risk.** It is intended for off-road and motorsport use only. You are
responsible for complying with the laws, emission rules and type approval
requirements in your country. A wrong flash can leave the ECU unusable without
a bench recovery. HRT Performance accepts no liability for damage to the
vehicle, the engine or the ECU.
