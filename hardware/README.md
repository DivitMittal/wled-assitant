# Hardware

A carrier PCB (KiCad 10) and a 3D-printable enclosure (build123d) for the
desk light. Every KiCad file here is **generated** from
[`carrier/generate.py`](carrier/generate.py): edit the generator, then
regenerate. The committed `.kicad_*` files are what you open in KiCad, send to
a fab, or inspect with the Konnect MCP.

![enclosure](../cad/out/wled-carrier/wled-carrier-preview.svg)

## Board

| Ref | Part | Purpose |
| --- | --- | --- |
| U1 | ESP32-S3 SuperMini on 2×9 pin headers | rows 15.24 mm apart; USB-C on the back edge |
| J1 | Phoenix MKDS 1,5/2-5,08 | PSU in: **pin 1 GND, pin 2 +4.75 V** |
| J2 | Phoenix MKDS 1,5/3-5,08 | LED strip: **+5V, DIN, GND** |
| C1 | 1000 µF 10 V low-ESR, ≤ 16 mm tall | bulk/inrush cap at the strip feed |
| R1 | 220 Ω | DIN series resistor (as wired today) |
| JP2 | 3-pad solder jumper, **1-2 bridged** | DIN source: 1-2 direct GPIO5, 2-3 through U2 |
| U2, C2 | 74AHCT1G125 (SOT-23-5) + 100 nF, **DNP** | 3.3 → 5 V buffer if direct drive ever gets flaky |
| J3 | JST B4B-XH-A | HTU21D: GND, 3V3, SDA (GPIO13), SCL (GPIO12), Qwiic order |
| D1, JP1 | 1N5819 + open solder jumper | optional PSU → module 5V for use **without** a USB host |
| H1–H4 | M3 holes, 4 mm from the corners | |

Power: the module runs from its own USB-C (the Adalight link), and the LED PSU
only shares ground. The 7 A path J1 → C1 → J2 is a +5V copper pour on F.Cu
with an unbroken ground plane on B.Cu. **Never close JP1 while USB goes to a
computer**: the PSU would back-feed the host's VBUS through the module.

The board matches `platformio_override.ini` (`led_data_pin = 5`,
`i2c_sda_pin = 13`, `i2c_scl_pin = 12`). Change both together.

## Regenerate

```sh
scripts/hardware                                              # board + checks + exports + enclosure
scripts/kicad python3 hardware/carrier/generate.py --export   # board only
uv run cad/enclosure.py hardware/carrier/mechanical.json      # enclosure only
```

`generate.py` fails unless `kicad-cli sch erc` and `kicad-cli pcb drc
--schematic-parity` are clean at every severity. Reports go to
`.validation/` (gitignored). `scripts/kicad` uses a native KiCad 10, or falls
back to the `kicad/kicad:10.0` container through Docker (`colima start` on
macOS; nixpkgs marks KiCad broken on Darwin). Enclosures need `uv`.

The `hardware-check` workflow is defined in `flake/actions/hardware-check.nix`.
Render it from the main checkout with `nix run .#render-workflows`, since jj
workspaces can't evaluate the flake.

## Enclosure

The tray takes 4× M3 heat-set inserts (4.0 mm holes) in its standoffs. Four
M3×25 cap screws pass through the lid bosses and the PCB into them, clamping
both. Cutouts:

- back: USB-C
- front: wire entry for both terminal blocks
- right: HTU21D cable slot (keep the sensor outside the box, away from the ESP32's heat)
- left: vents

Print the tray upright and the lid top-down; no supports needed. The outside
is 65.6 × 61.4 × 28.6 mm.

### Verify before you order or print

| Item | Source | Status |
| --- | --- | --- |
| SuperMini row spacing and pin order | two community KiCad footprints agree | check against your module's silkscreen |
| MKDS wire entry on the footprint's +Y side | stock KiCad footprint | check the datasheet |
| USB-C centre 5.1 mm and terminal openings 5 mm above the PCB, C1 ≤ 17 mm tall | estimates | measure; edit `cutouts` / `tallest_component_above_pcb` in `generate.py` |
| HTU21D breakout has I2C pull-ups | typical GY-21 boards do | otherwise add 4.7 kΩ to 3V3 at the sensor end |

## Why generated KiCad, not atopile

atopile 0.15 announces itself as the last CLI release. Its successor is a
hosted app that needs `ato auth login`. Plain KiCad files from a small
deterministic generator stay reviewable, buildable offline and in CI, and
openable in the KiCad GUI and [Konnect](https://github.com/mixelpixx/Konnect).
The generator library (`hardware/kigen/`) is shared with the TLTR repository's
pedal hub.
