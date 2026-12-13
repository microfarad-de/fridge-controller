# Fridge Controller Firmware

Secop BD35F compressor speed controller for a Dometic RML10 fridge retrofit. Arduino C++ for an ATmega328P (Arduino Pro Mini 8 MHz, 2 KB RAM, 1 KB EEPROM). Current version is in `fridge-controller.ino` (`VERSION_MAJOR/MINOR/MAINT`). GPL v3. Hardware, protocol and algorithm: `README.md`.

## Layout

- `fridge-controller.ino` - all firmware logic: main state machine (`loop ()`), input debounce, soft start (`setPwm`), speed adjustment and speed lock (`speedManager`), defrost (`defrostManager`), remote control (`remoteManager`, `cmdControl`), duty cycle measurement, EEPROM configuration (`Nvm_t`), CLI commands.
- `src/` - git submodules (Cli, Led, Nvm, Trace, MathMf). Do not edit them here; they live in separate repos. Init with `git submodule update --init` (URLs use SSH).
- `arduino-mk/` - submodule, Arduino-Makefile used by `Makefile`. `tools/` - submodule with the serial console.
- `test/` - system tests: the firmware ELF on a simulated ATmega328P (simavr), see Tests and `test/README.md`. Not compiled into the firmware.
- `doc/` - schematic, layout, datasheets. `release.sh` - stamps version/date into the `.ino` header and zips the source.

## Build

- `make` from the repo root (arduino-mk; `ARDUINO_DIR` is auto-detected from `/Applications/Arduino.app`). Output and the flash/RAM report go to `build-pro-8MHzatmega328/`.
- Uploading needs `MONITOR_PORT` and the custom bootloader with watchdog support (github.com/microfarad-de/bootloader).
- `SERIAL_DEBUG` and `CLOCK_MULTIPLIER` at the top of the `.ino` are debug aids; keep them off / 1 in commits.

## Tests

- `make test` builds the firmware and runs all scenarios in `test/sim/scenarios/` (~50 s; ~300x real time, 99.4 % of the `.ino` lines). `make -C test system SCENARIOS=... VERBOSE=1` for one scenario with a trace. `make -C test issues` runs `test/sim/scenarios/issues/`: the expected behaviour for known open issues, failing until each is fixed; a fixed issue's scenario moves into `test/sim/scenarios/`.
- Setup: `git submodule update --init test/sim/simavr` and `brew install libelf`. The submodule is the simavr fork `github.com/microfarad-de/simavr`, branch `timer-fixes`; simulator fixes go there as commits, not into this repo.
- Harness: `test/sim/board.c` (thermostat input, PWM from the Timer2 registers, LED, serial port, EEPROM), `test/sim/scenario.c` (scenario runner), scenarios `*.scn`. Command reference, gotchas and simulation limits: `test/README.md`.
- Rule: a fix of firmware behaviour gets a scenario that fails without it (check with a mutant firmware built in a scratch copy, `FIRMWARE_ELF=`). After changing firmware code, run `make test` and report the flash/RAM delta.

## Conventions and gotchas

- Cooperative loop with idle sleep between Timer0 ticks; never block. Long serial prints block the loop (9600 baud) and are acceptable only for replies.
- Remote protocol: the Node-RED flow (github.com/microfarad-de/inetbox2mqtt, `node-red/flows.json`, tab "Fridge") sends `c N` with CR LF via nastia-server's `serial-command` and runs `JSON.parse` on the whole reply. Every `c` reply must be exactly one JSON object with `"ok": N` (or `"error": N`) and nothing else; it reads the `c 30` keys `inputEnabled`, `speedLock`, `defrost`, `runtime`, `savedPwm`, `outputPwm`, `minRpmPwm`, `maxRpmPwm`, `dutyCycle`. Do not rename or drop them. `test/sim/scenarios/remote.scn` checks this.
- PWM values: smaller = faster (`minRpmPwm` 190 = 2000 RPM, `maxRpmPwm` 75). Timer2 runs phase correct PWM at 1960.8 Hz (prescaler 8, set in `setup ()`).
- `Nvm_t` is stored raw in EEPROM at address 0 with a CRC, the trace ring buffer follows it. Changing its layout or size invalidates stored data; add fields by consuming `reserved`. Update `nvmLayout` in `test/sim/board.c` with it.
- The Cli library holds at most 18 commands (17 used).
- No pin is left uninitialized: unused pins are `INPUT_PULLUP` (set at the start of `setup ()`); `test/sim/scenarios/pins.scn` checks every pin.
- RAM is at ~77 %: use `F("...")` for strings, no `String`, no heap, avoid `float`.
- Every function has a comment header (`/* ... */`) directly above its definition.
- Function declarations block at the top of the `.ino`: add a new declaration to the group it belongs to and keep that group's layout. The `cmd...` CLI handlers align their argument lists in one column (`int cmdSetMinRpmPwm        (int argc, char **argv);`); the `void` helpers use a single space (`void nvmWrite (void);`).

## Docs

Keep `README.md` (commands, remote protocol, algorithm) and `test/README.md` accurate when behaviour changes.
