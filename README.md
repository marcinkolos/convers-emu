# convers-emu

An emulator of the **Ford Convers+ instrument cluster** (Visteon IPC, software 11.22.01, Freescale MAC7100 / ARM7TDMI-S, big-endian).
It runs the cluster's own firmware on an emulated CPU, display and CAN buses, so the cluster can be driven from a virtual car or from recorded CAN logs, without the hardware.

> **This repository contains no Ford / Visteon software.** You must supply the two firmware files (`.vbf`) of the cluster yourself, see [Firmware](#firmware).
> Independent project, not affiliated with or endorsed by Ford or Visteon. Intended for research, interoperability and education.

## Features
- ARM7TDMI interpreter (ARM + Thumb, big-endian, cycle counting) and the MAC7100 peripherals the firmware uses: clock/PLL, PIT, interrupt controller, ADC, FlexCAN A/D, SPI, I2C + 24C16 EEPROM, external bus (flash and 400x240 display).
- Real firmware output: the 400x240 screen, warning lamps, gauge stepper positions and backlight.
- Virtual car (GUI): speed, RPM, fuel, coolant, doors, lights, ignition / power modes, TPMS, speed limiter, cruise control, ACC / forward alert, alarm and park heater (Webasto) state, warnings and pop-ups, steering-wheel keys.
- Media unit on MS-CAN: radio, CD, iPod, USB, phone (contacts, call lists) and navigation pages answered by a built-in model of the head unit.
- Engine malfunction warning (engine fault switch), Radio volume shown in the left panel ("Volume N", for about 3 s after a change); Polish language option (as-built).
- CAN log recording and replay on both buses (HS-CAN and MS-CAN). While a log supplies an ID the built-in feeder stays silent for it, but takes over after 300 ms without a log frame, so gaps in a recording do not trigger the cluster's timeout warnings; formats: `candump -L`, plain `candump`, SavvyCAN CSV, Vector ASC, and the logger text format with timers in ms (`H: id bytes<TAB>Timer: ms`, UTF-8 or UTF-16; `H` = MS-CAN and `L` = HS-CAN by default, the GUI's swap option inverts it).
- Runs about 6x faster than real time (about 17 million emulated instructions per second).

## Firmware
The emulator needs the cluster software, which is not distributed here. Put the two VBF files (application and external flash) into a `firmware/` folder, for example
`firmware/1122-preFL-main.vbf` and `firmware/1122-preFL-flash.vbf` (the name of one must contain `main`, of the other `flash`).
Other ways to point to them: `--firmware <dir>` on the command line, or the `CONVERS_FIRMWARE` environment variable. The program also looks for `firmware/` in parent folders and next to the executable.

The emulator is developed against ROM **11.22.01** only. EEPROM images are not needed: the factory-default image is built from the firmware itself
(the `gateway` variant, with MS-CAN enabled for the media unit, is built the same way); an own 2048-byte EEPROM image can be loaded in the GUI.

## Build and run
Rust (stable). On Windows without Visual Studio: toolchain `stable-x86_64-pc-windows-gnu` plus a MinGW-w64 in `PATH` (for example WinLibs).
```
cargo build --release
target/release/convers-emu            # GUI
target/release/headless --seconds 8 --out shot.png    # no window: boot, drive, save a screenshot
```
Tests (they need the firmware):
```
target/release/review                 # regression checklist of the emulated features, prints PASS / FAIL per line
target/release/canreplay              # self test of CAN recording / replay
cargo test -p arm7                    # CPU unit tests
```
`examples/selftest.log` is a short recorded drive (candump -L) that can be loaded in the GUI's "CAN log" section.

## Layout
| path | contents |
|---|---|
| `crates/arm7` | ARM7TDMI core |
| `crates/ipc` | the cluster: bus and memory map, peripherals (`devices.rs`), vehicle signals (`scenario.rs`), media unit model (`radio.rs`), CAN logs (`canlog.rs`), firmware loading (`firmware.rs`), `headless` / `review` / `canreplay` |
| `crates/gui` | `convers-emu`: egui application (emulation thread, control panel, screen, gauges and lamps) |
| `examples/` | sample CAN log |

## Notes and limits
- Timing values the manual does not give (flash wait states, crystal frequency, CAN frame time) are assumptions, not measurements from hardware.
- The bootloader (0x0 - 0x4FFF) is not part of the firmware files; a small stand-in forwards the vectors.
- The signal mapping was found by observing the firmware; the assignment of FlexCAN A / D to MS-CAN / HS-CAN is a hypothesis and logs from a real car are untested.
- Reading and replaying CAN data is the only goal; the emulator does not talk to real vehicles.

## License
[PolyForm Noncommercial License 1.0.0](LICENSE): free to use, modify and share for any non-commercial purpose (personal use, research, education, hobby projects, non-profit organizations).
Commercial use needs separate permission from the author. The license covers this source code only, not the cluster firmware, which stays the property of its owners.
