# Regression Tests

System tests that run the firmware on a simulated ATmega328P (simavr), driven by scenario files. Run them from the command line on the Mac:

| Command | What runs | Time |
|---|---|---|
| `make test` (repo root) | builds the firmware, then runs all scenarios in `sim/scenarios/` | ~50 s |
| `make -C test system` | the scenarios against the ELF already built in `build-pro-8MHzatmega328/` | ~47 s |
| `make -C test issues` | the open-issue scenarios in `sim/scenarios/issues/`, which fail until their issue is fixed | ~4 s |

The simulation runs about 300 times faster than real time: the 27 scenarios cover 12.2 simulated hours. They run in parallel; the wall time is set by `duty_wrap.scn` (3.2 simulated hours, ~42 s).

## Setup (once)

```sh
git submodule update --init test/sim/simavr
brew install libelf
```

simavr is built from the submodule; no AVR toolchain beyond the Arduino IDE's and no Homebrew simavr package is needed. The submodule is the fork `github.com/microfarad-de/simavr`, branch `timer-fixes` (upstream simavr plus timer fixes, shared with the nixie-clock project). `test/Makefile` builds it in a copy in `test/build/simavr`. simavr's Makefile may print "Please install avr-gcc": harmless, that is only needed for simavr's own examples.

## How it works

The scenarios run the same `fridge-controller.elf` that arduino-mk builds for flashing; nothing is recompiled or stubbed.

1. `test/Makefile` passes the ELF (`FIRMWARE_ELF`) and the scenario files to `build/fridge-sim`.
2. `fridge-sim` (`sim/scenario.c`) starts one process per scenario, up to one per CPU at a time.
3. Each process loads the ELF into a fresh simulated ATmega328P at 8 MHz (`board_init ()` in `sim/board.c`). EEPROM starts erased, so the firmware writes its default configuration.
4. The scenario is executed line by line: commands drive the simulation (time, thermostat input, serial commands, EEPROM) or check its state.

Harness files: `sim/board.c` (simulated board: input, PWM, LED, serial port, EEPROM), `sim/scenario.c` (scenario parser and runner), `sim/sim.h`.

### Pass and fail

The checkpoints of a scenario are its `expect` commands. A scenario fails at the first of:

- an `expect` that does not match;
- a `run until ... max <duration>` whose condition is not met in time;
- a command error (unknown command, field or bad argument), so a typo cannot let a scenario pass;
- the simulated CPU crashing or stopping.

After the last line every scenario also checks that no unexpected reset (watchdog, crash) happened. `fridge-sim`, and with it `make`, exits nonzero if any scenario failed.

### Running

```sh
make -C test system                                         # all scenarios
make -C test system SCENARIOS=sim/scenarios/remote.scn      # one scenario
make -C test system SCENARIOS=... VERBOSE=1                 # trace every command with the simulated time
make -C test system FIRMWARE_ELF=/path/to/other.elf         # test another build (e.g. an older commit)
```

A failure prints the file, line, simulated time (h:mm:ss.mmm) and what was expected:

```
    on_off.scn:37: [t=0:09:08.586] expected compressor on, pwm is 0
FAIL  on_off.scn (simulated 549 s in 2.1 s)
```

## Scenarios

| Scenario | Checks |
|---|---|
| `pins.scn` | every pin configured: D11, D13 outputs, D12 and all unused pins inputs with pull-up |
| `boot.scn` | blank EEPROM: banner and help, defaults written with a valid CRC, initial status, LED pattern, trace log, a setting survives a reboot |
| `boot_crc_message.scn` | no CRC failure message or CRC FAIL trace entry on a first boot with a blank EEPROM, also not at the first compressor start (regression test for the fixed spurious message) |
| `on_off.scn` | 1 s input debounce, minimum on 9 min and off 3 min, first start without the off wait, the four LED patterns |
| `soft_start.scn` | faster speeds ramp 5 PWM steps per 10 s, slower speeds and stops are immediate, ramp restarts from 195 after a stop |
| `spdr0_speed_change.scn`, `spdr0_start.scn` | the soft start also applies with the speed adjustment disabled (`spdr 0`): a remote speed change while running and a start at a saved high speed both ramp (regression tests for the fixed speed jump) |
| `speed_lock.scn` | minimum speed until 10 min on, lock again after 20 min off (saved speed reset), speed commands ignored while locked, PWM frequency 1960.8 Hz |
| `speed_adjust.scn` | duty cycle above target: faster by one step per minute down to `maxRpmPwm`; off below target minus hysteresis: slower by one step per minute; `spdr 0` |
| `defrost.scn` | runtime and duty cycle start a defrost at the next switch-off (states 0, 2, 1), compressor held off for the defrost time, maximum speed afterwards; `c 20`..`c 23` |
| `remote.scn` | the protocol of the Node-RED fridge flow: every reply is exactly one JSON object with `"ok": N`; status keys, on/off, ping keep-alive, speed levels `c 2`..`c 10` as the flow computes them, 10 min timeout, `c 12`, errors; finding 2 (non-numeric argument) |
| `remote_speed_first.scn` | a speed command (`c 1`..`c 10`) as the first remote command keeps the compressor in the state the thermostat set (running or off); within remote control it does not change the on/off state (regression test for the fixed stop) |
| `remote_speed_override.scn` | under remote control the duty cycle based speed adjustment is suspended (no increase while running, no decrease while off) and resumes when remote control ends (regression test for the fixed override of the remote speed) |
| `remote_speed_takeover.scn` | remote control taking over during a speed increase (running) or a speed decrease (off) stops the adjustment at once |
| `remote_defrost_max_speed.scn` | under remote control the maximum speed request at the end of a defrost is still applied |
| `cli_config.scn` | every setter stores its value (checked right away) and survives a reboot; out-of-range values fall back to the default, 8-bit wrap-around (finding 2); CLI `on`/`off` |
| `crc.scn` | a valid EEPROM change applies at the next compressor start; a CRC mismatch resets to the defaults and delays the start by the minimum off time; a corrupted magic word is reported as a CRC failure too |
| `defrost_limits.scn` | the duty cycle limit (`defc`) blocks a defrost while the compressor runs too much; a pending defrost is cancelled and the runtime reset when the compressor stays off longer than the defrost duration |
| `defrost_disable.scn` | `defd 0` during an active defrost ends it at once (normal minimum off time, state -1) and a duration enables it again; `c 21` outside remote control |
| `duty_wrap.scn` | duty cycle averages with the default 60 min window before and after the ring buffer wraps (~121 min uptime), computed by hand from an on/off pattern |
| `duty_wrap_running.scn` | the wrap while the compressor runs: no stray write into the following state (remote control stays off) |
| `speed_min_limit.scn` | the speed decrease stops exactly at minimum RPM (190), also when a step would overshoot it |
| `pwm_range_change.scn` | after `pwmh`/`pwml` the saved speed and the running output are within the new range at once; a faster speed is reached with the soft start; a change while the compressor is off does not start it (regression test for the fixed missing clamp) |
| `pwm_range_pending.scn` | a remote speed command kept pending by the speed lock is clamped to a PWM range changed in the meantime |
| `cli_errors.scn` | the status screen (`s`); setters without an argument are ignored without a reply; unknown command; trace level 0 stops logging, 1 resumes it |
| `nvm_repair.scn` | out-of-range values of the remaining fields fall back to their defaults through the CLI |
| `nvm_boot_repair.scn` | an out-of-range field in intact EEPROM data (valid magic word and CRC) read at boot or at a compressor start falls back to its default on its own; the other settings are kept, the start is not delayed (regression test for the fixed reset of the whole configuration) |

Scenarios marked with a PLAN.md finding check today's behaviour of a known issue; change them together with the fix.

### Open issues (`sim/scenarios/issues/`)

A scenario for a known firmware issue describes the expected behaviour and fails until the issue is fixed. Such scenarios go into `sim/scenarios/issues/`, which is not part of `make test`; run them with `make -C test issues`. When an issue is fixed, its scenario moves into `sim/scenarios/` and the scenarios that pinned the old behaviour are updated. Check a new one both ways: it fails on today's firmware at the issue, and it passes on a scratch firmware with a prototype fix.

There are no open issue scenarios at the moment: the five written so far (speed command as the first remote command, speed adjustment overriding the remote speed, one invalid field at boot resetting the configuration, PWM range change not clamping the speed, spurious CRC message at the first boot) are fixed and are now regular scenarios.

The scenarios were validated by mutation: 31 planted firmware bugs (debounce, timings, ramp, speed directions and limits, defrost conditions, hold and cancel, remote timeout, speed mapping, broken JSON, CRC reset, pull-up, missing EEPROM write, LED pattern, PWM prescaler, max speed after defrost, `c 21`, ring buffer wrap and bound, status screen, argument check, config repair, `defd 0`), 28 caught. The other 3 change nothing observable: a comma printed without a newline (still valid JSON), a removed `Trace.stop ()` (the trace macro checks the level anyway), and `c 21` forcing remote control on (it times out at once, as no `c 0`..`c 11` refreshed it).

Firmware line coverage over all scenarios (measured with a coverage-instrumented copy of the harness, see the `simavr` skill): 522 of 525 lines of `fridge-controller.ino`. The 3 remaining lines cannot be reached: the duty cycle logger's catch-up after a loop stall of 2 s or more (no command blocks the loop that long; the trace dump keeps the logger running through its callback), and a zero-sample guard in `dutyCycleCalculate ()` (it is only called with at least one sample).

## Simulated hardware

| Hardware | Simulation |
|---|---|
| Thermostat input D12 (PB4) | `input on`: the RML10 pulls the pin low (set as an external pin state, which overrides the pull-up); `input off`: the pin floats and only the firmware's internal pull-up makes it read high |
| Compressor PWM D11 (OC2A) | read from the Timer2 registers: `TCCR2A` COM2A (analogWrite 1..254: value = `OCR2A`), `PORTB3` for analogWrite 0 and 255 (digitalWrite), frequency from the prescaler and waveform mode. The registers define the waveform exactly on the chip; simavr's pin waveform does not (see limits) |
| LED D13 (PB5) | durations of the last complete on and off phases |
| Serial port (9600 baud) | lines sent with CR LF as nastia-server's `serial-command` sends them, one byte per 1.25 ms; all output captured |
| EEPROM | simavr EEPROM, starts erased (0xFF), survives `reboot`; `nvm` patches `Nvm_t` fields and recomputes the CRC like `crcCalc ()` in `src/MathMf` |
| Watchdog | simavr watchdog (8 s); any reset other than `reboot` fails the scenario |

## Scenario commands

One command per line, `#` starts a comment. Durations: `ms`, `s`, `min`, `h` (e.g. `1500ms`, `4min`; one unit per value). Text arguments (`send`, `serial`) are taken as written, spaces included.

Drive the simulation:

| Command | Meaning |
|---|---|
| `run <duration>` | simulate |
| `run until compressor on\|off [max <duration>]` | simulate until the compressor is on / off (default max 10 min); fails on timeout |
| `run until pwm <min> <max> [max <duration>]` | simulate until the PWM value is in the range |
| `run until serial <text> [max <duration>]` | simulate until the serial output since the last `send` or `mark` contains text |
| `input on\|off` | thermostat requests cooling or not |
| `send <text>` | send a command line (CR LF); later serial checks look at the output after it |
| `mark` | later serial checks look at the output from now on |
| `nvm <field> <value> [nocrc]` | patch an `Nvm_t` field in EEPROM (names: `nvmLayout` in `sim/board.c`), CRC updated unless `nocrc`; the firmware reads it at the next boot or compressor start |
| `reboot` | power-on reset, EEPROM kept |
| `eeprom save\|load <file>` | dump or load the 1 KB EEPROM |
| `print [serial]` | print PWM, frequency, LED (and the serial output since the last `send`); debugging, no check |

Check (the checkpoints):

| Command | Passes if |
|---|---|
| `expect compressor on\|off` | the PWM value is > 0 / 0 |
| `expect pwm <min> [<max>]` | the PWM value (analogWrite 0..255; smaller = faster) is in the range |
| `expect pwm-frequency <min> <max>` | the PWM frequency in Hz is in the range |
| `expect led on\|off` | the LED is steady on / off for at least 3 s |
| `expect led blink <on ms> <off ms>` | the last complete on and off phases match within 10 % (let two periods pass after a pattern change) |
| `expect serial <text>` / `expect no-serial <text>` | the output since the last `send` or `mark` contains / does not contain text |
| `expect reply <key> <min> [<max>]` | the complete reply to the last `send` (waited for, plus 600 ms) is exactly one flat JSON object, and key is in the range |
| `expect status <key> <min> [<max>]` | sends `c 30` (does not change the state) and checks key the same way |
| `expect nvm <field> <min> [<max>]` | the `Nvm_t` field in EEPROM is in the range |
| `expect nvm-crc ok\|bad` | the CRC stored in EEPROM matches the configuration |
| `expect pin <D0..D13\|A0..A5> input\|input-pullup\|output` | the pin is configured that way (`DDRx`/`PORTx`) |

### Adding a scenario

1. Write `sim/scenarios/<feature>.scn`, starting with a comment that says what is checked.
2. Shorten long timings through the CLI where the firmware allows it (`duty 10`, `defd 5`, `defr 1`, `ond 1`); the `#define` delays (speed lock 10/20 min, remote timeout 10 min) cannot be changed.
3. Check that the scenario fails when the behaviour it covers is broken: build a mutant firmware in a scratch copy of the repository and run the scenario with `FIRMWARE_ELF=`.

A fix of firmware behaviour gets a scenario (or a changed one) that fails without the fix.

### Gotchas

- Each `expect status` and `expect reply` takes about 1 s of simulated time (the reply at 9600 baud plus 600 ms); scenarios with tight timings leave margins.
- Printing a reply blocks the firmware's loop for ~250 ms, which stretches the current LED phase: check the LED before a status query.
- The boot output (banner and help screen) takes ~2 s; wait for it (`run until serial 0 RPM:   0 / 255  (0%) max 5s`, then `run 1s`) before the first status query, or the reply is mixed with it. Anchor waits on output that is always there, not on messages of known issues: until it was fixed, a spurious CRC failure message followed the help on every first boot.
- After 10 min without `c 0`..`c 11` the firmware leaves remote control and follows the thermostat input again: set the input to what the scenario expects, or send a keep-alive.

### Known simulation limits

- simavr drives the OC pins of the phase correct PWM modes like fast PWM (set on overflow, cleared on one compare match) and re-drives them from `PORTB` on every port write, so the waveform on D11 is wrong. The harness reads the registers instead. A fix would go into the simavr fork (`avr_timer.c`, compare output in the dual-slope modes).
- simavr re-applies an internal pull-up on every write to the port register, overriding a level driven by a pin IRQ; the harness drives the input with `AVR_IOCTL_IOPORT_SET_EXTERNAL`.
- `Nvm_t` field offsets are hard-coded in `sim/board.c` (`nvmLayout`); update them when the struct changes. `boot.scn` checks every default, which catches a wrong offset.
- Not covered: the analog side (optocoupler, the Secop controller's response to the PWM), the HC-05 Bluetooth link, the bootloader and upload. Verify those on hardware.
