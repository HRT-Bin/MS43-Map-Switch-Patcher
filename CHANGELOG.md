# Changelog - HRT Performance Map Switch

## Open-source release (2026-12-15)

- Published as free and open-source software under the GPL-3.0 with an
  attribution term (see NOTICE.md). The first upload was briefly MIT.
- All text is now in English: the GUI, log messages, code comments and docs.
- New GUI in the HRT Performance design, with logo, About dialog and a link
  to the website.
- Removed the internal VIN lock, the read-hook hardening and the sales list.
  The patched file runs on any car. The firmware code is byte-identical to
  R1.2 without a lock, so it is the same code that was tested in the car.
- The XDF header now names HRT Performance and the project website.
- Firmware release stays **R1.2**. Output bins are byte-identical to the
  R1.2 patcher without the lock.

## R1.2 (2026-10-24)

- MS43X: no-lift-shift is now fully per slot. Besides `c_conf_nls` (since
  R1.1), the 7 NLS parameters are switched per slot as well: minimum speed,
  minimum pedal, rpm offset at activation, ignition offset RON98/E85 and AFR
  target RON98/E85.
- 069: no functional change (also stamped R1.2).

## R1.1 (2026-10-22)

- MS43X: no-lift-shift (`c_conf_nls`) can be switched per slot, so launch
  control and no-lift-shift can each be on or off per slot. `c_conf_ral`
  (rolling anti-lag on/off) stays global, and only its ignition offset is per
  slot.
- XDF: the description of the RAL ignition offsets is fixed (it wrongly said
  "no lift shift").
- Version scheme changed to Major.Minor. The stamp carries the minor number in
  byte 7, and R1 bins stay R1.
- 069: no functional change.

## R1 (2026-10-20)

- First numbered release. MS43X: 18 maps + 16 constants. 069: 13 maps + 3
  constants. The 069 code lives at 0x4C000, so it is compatible with the
  community patchlist.
- English XDF. Disabled constants and switched stock maps are marked.
  The release stamp is written into the bin.

## How to tell the version

- File name: `..._R<n>...`
- GUI: window title
- XDF: title `... HRT Performance Map Switch R<n>` and the entry `MS_release`
  (Setup) = release of the flashed bin
- Bin: 8-byte stamp `MSRV` (MS43X @0x71470, 430069 @0x72170). Older bins
  without a stamp count as "before R1". The minor number (e.g. R1.1) is in the
  last stamp byte.
