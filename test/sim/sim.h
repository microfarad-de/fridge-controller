/*
 * Fridge Controller system test harness: shared declarations
 *
 * The harness runs the unmodified firmware ELF on a simulated ATmega328P
 * (simavr) and models the hardware around it:
 *   board.c    - simavr setup, thermostat input, compressor PWM, LED, serial port, EEPROM
 *   scenario.c - scenario file parser and runner (main)
 *
 * This source file is part of the Fridge Controller Arduino firmware
 * found under http://www.github.com/microfarad-de/fridge-controller
 *
 * Copyright (C) 2026 Karim Hraibi (khraibi at gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef __SIM_H
#define __SIM_H

#include <stdint.h>
#include <stddef.h>
#include "sim_avr.h"

#define SIM_FREQUENCY 8000000UL  // ATmega328P clock of the Arduino Pro Mini 8 MHz

/* ---- board.c ---- */
int         board_init (const char *elfPath);          // fresh chip with the firmware loaded; 0 on success
uint64_t    board_cycle (void);                        // simulated CPU cycles since power-up (across resets)
uint64_t    board_ms (void);                           // simulated milliseconds since power-up
int         board_run_until (uint64_t cycle);          // simulate up to board_cycle () == cycle; 0 ok, -1 CPU crashed or stopped
void        board_input (int cooling);                 // thermostat input D12: 1 = RML10 requests cooling (pin low)
void        board_pwm (int *value, double *hz);       // compressor PWM on D11 now (Timer2 registers):
                                                       // analogWrite value 0..255, frequency (0: constant level)
int         board_led (void);                          // LED D13 level now
uint64_t    board_led_ms_since_edge (void);            // time since the last LED edge (ms)
void        board_led_blink (uint64_t *onMs, uint64_t *offMs);  // durations of the last complete on and off phases
void        board_serial_send (const char *line);      // queue a line (plus CR LF) for the serial input
size_t      board_serial_mark (void);                  // current end of the serial output
const char *board_serial_output (void);                // all serial output since power-up (NUL terminated)
enum { PIN_INPUT, PIN_INPUT_PULLUP, PIN_OUTPUT };
int         board_pin_mode (const char *pin);          // D0..D13, A0..A5: PIN_INPUT/_PULLUP/_OUTPUT, -1 unknown
int         board_eeprom_save (const char *path);      // dump the 1 KB EEPROM to a file (0 ok)
int         board_eeprom_load (const char *path);      // load the EEPROM from a file (0 ok)
int         board_nvm_write (const char *name, int32_t value, int fixCrc);  // patch an Nvm_t field in EEPROM (0 ok)
int         board_nvm_read (const char *name, int32_t *value);  // read an Nvm_t field from EEPROM (0 ok)
int         board_nvm_crc_ok (void);                   // the CRC stored in EEPROM matches the Nvm_t contents
void        board_reboot (void);                       // power-on reset keeping the EEPROM
int         board_unexpected_resets (void);            // resets other than board_reboot () (watchdog, crash)

#endif // __SIM_H
