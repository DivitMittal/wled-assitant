---
description: hardware/ and cad/ knowledge — generated KiCad 10 carrier board and build123d enclosure
applyTo: "{hardware/**,cad/**,scripts/kicad,scripts/hardware}"
---

# AGENTS (hardware/, cad/)

## OVERVIEW

`hardware/carrier/generate.py` is the source of truth for the KiCad 10 carrier board (`hardware/kigen/` is the generator library, shared with the TLTR repo). `cad/enclosure.py` (build123d) builds the tray + lid from the generated `mechanical.json`.

## RULES

- Never hand-edit generated `.kicad_*`, `mechanical.json`, `docs/` or `cad/out/`. Change `generate.py`, then `scripts/hardware` (or `scripts/kicad python3 hardware/carrier/generate.py --export`).
- A generator must exit 0: ERC, DRC and `--schematic-parity` clean at all severities, 0 unconnected. Board UUIDs are seeded, so regeneration is byte-stable; the `hardware-check` workflow fails on drift.
- Board wiring must match `platformio_override.ini` `[wled_assitant]` (GPIO5 data, SDA 13, SCL 12). Change both together.
- `scripts/kicad` runs native KiCad 10, else the `kicad/kicad:10.0` container (nixpkgs KiCad is broken on Darwin). Reports go to gitignored `.validation/`.
- Konnect MCP (`apm.yml`) needs the `konnect` binary on PATH; an MCP listing alone does not prove it can reach the board.

## DESIGN FACTS

| Item | Value | Status |
| --- | --- | --- |
| SuperMini header rows | 2×9, 15.24 mm apart, 2.54 mm pitch; left `TX RX 1-7`, right `5V GND 3V3 13-8` | two community footprints agree (unverified on the board) |
| LED data | GPIO5 → JP2 (1-2 bridged) → R1 220 Ω → J2 DIN | matches hardware confirmed 2026-10-08 |
| Level-shift fallback | U2 74AHCT1G125 + C2 footprints, DNP; fit and move JP2 to 2-3 | design only |
| Module power | own USB-C; PSU shares GND only. JP1 + D1 (1N5819) feed 5V from the PSU, open by default | never close JP1 with a USB host attached |
| 7 A path | J1 → C1 1000 µF → J2 on an F.Cu +5V pour, return via unbroken B.Cu GND plane | |
| HTU21D | JST-XH 4-pin, Qwiic order GND/3V3/SDA/SCL; pull-ups from the breakout | |
