# Load-cell test fixture v2 — handoff

Handed over 2026-12-02 by Lego Dai. This file is written for you **and your Claude agent**: read it first, then `cad/README.md` (Chinese, full detail: BOM, assembly order, calibration).

## What it is

A bench fixture that measures the grip force of the Anvil D4310 gripper so we can verify the gripper's force estimation.

- **DUT side (fixed):** two longitudinal 2020 extrusions → machined base plate → swappable cradle → gripper. The motor sits in a Ø57 half-round cradle; the gripper is screwed to the cradle with its 3 side M3 holes.
- **Load-cell side (floating):** two posts → top beam → MGN9 200 mm rail → MGN9C block → load-cell bracket → 80 × 12.7 × 12.7 bar load cell (2 / 5 / 10 kg). The carriage slides freely along X, so when the gripper closes it self-centres and both fingers see the same force.
- **Contact:** two Ø8 steel balls (one in the bracket back plate, one in the press plate on the load cell), 57.4 mm apart, centred on X = 0, at height Y = 64.
- **Readout:** ADS1256 8-ch 24-bit board + Raspberry Pi Pico (SPI0), both on printed plates on the back of the front cross extrusion, wires hidden in the T-slots.
- **Testing another gripper:** the base plate has a fixed interface (4 × M5 tapped, 2 × Ø5 dowel holes). Make a new cradle with that interface that puts the DUT's finger centreline at X = 0, Y = 64.

Overall frame 290 (X) × 185 (Z) × 166.5 (Y) mm; with the printed extensions the longitudinal rails reach +200 mm further in +Z.

## Conventions (must keep)

- Units mm. **Y up, gripper approaches from +Z, fingers close along X.** X = 0 is the motor axis / finger centre.
- Frame: front cross at Z = 0 (Y 0..20), posts at X = ±135, beam Y 146.5..166.5, longitudinals at X = ±50 from Z = 10 to 175, base plate Z 65..175.
- The floating carriage sweeps up to X ≈ ±80 (Y ≥ 46.5). Anything mounted near the front cross must stay outside that envelope.
- Design rules the owner insists on:
  - no extrusion may stick out past the frame (exact cut lengths, ordered cut-to-length);
  - joints are plain 2020 corner brackets only (no L-plates, no end-tapping);
  - standard, easy-to-buy hardware only; no machining of bought parts;
  - flat-bottom counterbores, never countersinks;
  - FDM hole sizes: M3 Ø3.4 (not bigger), M5 Ø5.8, M2 Ø2.4;
  - after every geometry change: run an interference check, re-render previews, and give an exact screw / nut BOM.

## Files

```
HANDOFF.md                  this file
CLAUDE.md                   short pointer for Claude Code (+ notes for the old v1 page)
index.html                  OLD v1 concept page (three.js), out of date — ignore unless asked
cad/build_fixture.py        SOURCE OF TRUTH — CadQuery script, all dimensions are parameters at the top
cad/README.md               full documentation (Chinese): BOM, assembly, calibration, wiring table
cad/weight_sensor_2kg.step  vendor model of the load cell (imported by the script)
cad/out/*.step              generated outputs (see table)
cad/out/preview_*.png       renders
ref/gripper_base.stp        D4310 gripper body from anvil-gripper-hw (reference only, for interference checks)
```

| Output STEP | What | Made by |
|---|---|---|
| `loadcell_fixture_v2_asm.step` | full assembly incl. every screw, T-nut, bracket | — |
| `loadcell_fixture_v2_with_gripper.step` | same + gripper reference | — |
| `base_plate.step` | base plate, 6061 10 mm | CNC |
| `loadcell_bracket.step` | load-cell bracket | CNC |
| `press_plate.step` | press plate | CNC |
| `cradle_D4310_gripper.step` | DUT cradle | CNC |
| `cradle_D4310_gripper_PRINT.step` | same, FDM clearances | print |
| `shim_1.5.step` | 1.5 mm shim under load-cell fixed end | laser / stock |
| `ads1256_adapter_plate_PRINT.step` | ADS1256 mounting plate | print |
| `pico_holder_PRINT.step` | Pico mounting plate | print |
| `long_extension_PRINT_x2.step` | 20 × 20 × 250 printed 2020 extension, print 2; slots sized for M5 square nuts | print |
| `long_extension_TEST_30mm.step` | 30 mm test slice of the same section — print first to check the nut fit | print |

## How to edit (no CAD software needed)

**Edit the script, not the STEP.** The STEP files are exports; any change made directly to a STEP will be lost the next time someone regenerates, and STEP has no feature history.

```bash
pip install cadquery==2.8.0          # tested version
python cad/build_fixture.py ref/gripper_base.stp
```

This rewrites everything in `cad/out/`. Without the argument it skips `loadcell_fixture_v2_with_gripper.step`. Previews are rendered separately with VTK (ships with cadquery). The rendering scripts are not in this package, so write a small offscreen VTK renderer if you need new images.

Code comments are in Traditional Chinese. Key parameters:

| Parameter | Controls |
|---|---|
| `H` | contact / motor-axis height (64) |
| `GRIP_Z0` | where the gripper sits in Z (sets fingertip contact point) |
| `RAIL_L`, `RAIL_END_GAP`, `LONG_X` | frame size; cut lengths are derived and printed by `main()` |
| `CRADLE_FIT` | CNC vs print clearances for the cradle |
| `LONG_EXT_L` | printed extension length (250 — max that fits straight on a Bambu P1S 256 bed) |
| `_profile_2020(...)` | generic 2020 section, used only for the aluminium extrusions in the assembly model |
| `_profile_sqnut_print()`, `SQ_NUT_*`, `PRINT_SLOT_W`, `SCREW_TIP_DEPTH` | printed extension section. The real frame is **Chinese GB (國標) 2020** used with **thin M5 square nuts (8 × 2.7)**. The slot is 8.3 wide inside with a 5.6 opening. 8.3 is smaller than the nut's section diagonal (8.44), so the nut slides but can neither spin (≤ 2°) nor tilt along the slot (≤ 1.75°). Earlier versions failed: at 11.6 wide the nut spun, and at 8.5 wide it tilted and popped out through the soft printed lip. Keep `SQ_NUT_CLR` ≤ 0.2 |
| `ADC_*` | ADS1256 board size / hole pattern / plate position |
| `PICO_*` | Pico plate position and standoff height |

`build_parts()` returns every part as `(name, workplane, colour)`. Use it for interference checks: intersect solid pairs and report any volume > 0.01 mm³. Also shift the carriage parts by X = +96.1 / −85.0 to check full travel.

If your agent works in another tool that only takes STEP (for example a mesh or B-rep editor), import the single-part STEPs. Then tell the owner the script is out of sync, or port the change back into `build_fixture.py`.

## Current status (please confirm with Lego before relying on it)

**Physical build** — frame assembled around 2026-11-10. It differed from the CAD at that time:
- The load cell was flipped: M4 end fixed with M4×35 because M5×35 wasn't on hand. Lego has since been told to buy M5×35 SHCS and may have reverted.
- The 1.5 mm shim was lost and washers were used instead (thickness unconfirmed).
- The press plate was glued on instead of screwed.
- **No steel balls yet:** flat contact, span ≈ 51 mm instead of 57.4.
- The limit screw gap is set to 0.3 mm (feeler gauge).

**Designed, not yet confirmed built:**
- ADS1256 plate, Pico holder, and 200 mm extensions.
- The **ADS1256 hole pattern 58 × 38 and board 65 × 45 were estimated from a photo.** Measure with calipers and update `ADC_*` before printing.
- The original M5×25 thumb screws for the cradle were unavailable. Use M5×30 wing screws instead.

**Printing notes:**
- Print the 30 mm test slice first and check the square nut slides and locks. Then print the 250 mm extensions **lying on a side face** so layer lines run along the length, otherwise they snap when cantilevered. Use PETG, ≥ 5 walls, ≥ 60 % infill, laid straight on the bed (250 is the P1S limit with ≤ 3 mm brim).
- Cradle / plates: PETG or PLA-CF, ≥ 4 walls, ≥ 50 % infill.

**Pico notes:**
- The Pico is mounted flipped (header / silkscreen side out), so BOOTSEL can't be reached. Flash with `picotool reboot -u -f` or `machine.bootloader()`.
- The wiring table (ADS1256 J1/J3 → Pico GP16–21, VBUS, GND) is in `cad/README.md`. Measure DVDD before connecting 3V3.

**Out of date / not part of the generated design:**
- `cad/solidworks/*.SLDASM`: older assemblies, without the ADS / Pico / extension. Use the STEP files in `cad/out/` instead.
- `側重平台.STEP` and `零件792.STEP` in the repo root: two identical 150 × 150 × 5 plates drawn separately by Lego, not produced by the script. Ask Lego what they are for.
- `index.html`: out of date (v1 concept).
- Firmware: not written here.
