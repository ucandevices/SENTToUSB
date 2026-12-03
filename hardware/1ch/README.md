# SENT USB converter, 1 channel (STM32F042)

KiCad 9 project of the 1-channel SENTToUSB dongle (opens in KiCad 9 and 10).

| File | Content |
|---|---|
| `sent_pcb.kicad_pro` / `.kicad_sch` / `.kicad_pcb` | Project, schematic, PCB |
| `sent_pcb_1ch_schematic.pdf` | Schematic as PDF |
| `fab/` | JLCPCB gerbers, BOM and pick-and-place |
| `AA.kicad_sym`, `*.pretty` | Project symbol and footprint libraries |

Footprints with the `PCM_JLCPCB:` prefix come from the JLCPCB library in KiCad's Plugin and Content
Manager. The PCB file contains every footprint, so the board opens without it.

Firmware: the root of this repository. License: MIT, see [`../../LICENSE`](../../LICENSE).
