/*
 * Fridge Controller system test harness: simulated board
 *
 * Pin mapping (see fridge-controller.ino):
 *   D12 = PB4  thermostat input from the RML10 relay output (active low, internal pull-up)
 *   D11 = PB3  compressor speed PWM (OC2A, Timer2 phase correct) to the optocoupler
 *   D13 = PB5  LED
 *   D0/D1      serial port (9600 baud, HC-05 Bluetooth module)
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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim.h"
#include "sim_elf.h"
#include "sim_cycle_timers.h"
#include "avr_ioport.h"
#include "avr_uart.h"
#include "avr_eeprom.h"

#define EEPROM_SIZE   1024
#define INPUT_BIT     4    // D12 = PB4
#define PWM_BIT       3    // D11 = PB3
#define LED_BIT       5    // D13 = PB5
#define SERIAL_BYTE_CYCLES (SIM_FREQUENCY / 800)  // 1.25 ms per input byte, a bit slower than 9600 baud

/* Simulator and time */
static avr_t   *avr;
static uint64_t cycleOffset;      // simulated cycles before the last reset (avr_reset clears avr->cycle)
static uint64_t lastCycle;        // avr->cycle after the previous instruction, to detect a reset
static int      resets, expectedResets;  // all resets, and those caused by board_reboot()

/* Inputs, re-applied after every reset (avr_reset clears the simulated peripherals) */
static int      inputCooling;     // thermostat requests cooling: D12 driven low

/* LED pin D13 */
static int      ledLevel;
static uint64_t ledEdgeCycle;     // cycle of the last edge
static uint64_t ledOnCycles, ledOffCycles;  // durations of the last complete on and off phases

/* Serial port */
static char    *serialOut;        // everything the firmware sent, NUL terminated
static size_t   serialLen, serialCap;
static char     serialIn[256];    // bytes queued for the firmware
static size_t   serialInHead, serialInTail;
static int      serialFeeding;    // feeder cycle timer registered


/* Simulated time since power-up, continuing across resets */
uint64_t board_cycle (void) { return cycleOffset + avr->cycle; }
uint64_t board_ms (void)    { return board_cycle () / (SIM_FREQUENCY / 1000); }

/* End-of-scenario invariant (checked by scenario.c) */
int      board_unexpected_resets (void) { return resets - expectedResets; }


/* Called by simavr whenever the LED pin D13 changes: keeps the last on and off durations */
static void ledHook (struct avr_irq_t *irq, uint32_t value, void *param) {
  (void)irq;
  (void)param;
  uint64_t c = board_cycle ();
  int now = value ? 1 : 0;
  if (now == ledLevel) return;
  if (ledLevel) ledOnCycles  = c - ledEdgeCycle;
  else          ledOffCycles = c - ledEdgeCycle;
  ledEdgeCycle = c;
  ledLevel = now;
}


/* Called by simavr for every byte the firmware transmits on the serial port */
static void uartHook (struct avr_irq_t *irq, uint32_t value, void *param) {
  (void)irq;
  (void)param;
  if (serialLen + 2 > serialCap) {
    serialCap = serialCap ? serialCap * 2 : 65536;
    serialOut = realloc (serialOut, serialCap);
    if (!serialOut) { fprintf (stderr, "out of memory\n"); exit (2); }
  }
  serialOut[serialLen++] = (char)value;
  serialOut[serialLen] = 0;
}


/*
 * Cycle timer: hand the next queued byte to the UART receiver, one byte per
 * SERIAL_BYTE_CYCLES so that the firmware's receive buffer never overflows.
 * Returns the absolute cycle of the next call, 0 when the queue is empty.
 */
static avr_cycle_count_t serialFeed (avr_t *a, avr_cycle_count_t when, void *param) {
  (void)param;
  if (serialInHead == serialInTail) {
    serialFeeding = 0;
    return 0;
  }
  avr_raise_irq (avr_io_getirq (a, AVR_IOCTL_UART_GETIRQ ('0'), UART_IRQ_INPUT), (uint8_t)serialIn[serialInTail]);
  serialInTail = (serialInTail + 1) % sizeof serialIn;
  return when + SERIAL_BYTE_CYCLES;
}


/* Start the serial feeder if bytes are queued and it is not running */
static void serialStart (void) {
  if (serialFeeding || serialInHead == serialInTail) return;
  serialFeeding = 1;
  avr_cycle_timer_register (avr, SERIAL_BYTE_CYCLES, serialFeed, NULL);
}


/*
 * simavr's default sleep callback (avr_callback_sleep_raw) waits in real time until the
 * wall clock catches up with the simulated time. The firmware sleeps between Timer0
 * ticks (SLEEP_MODE_IDLE), so that would slow the simulation down to real time.
 * Simulated time only: return at once.
 */
static void noSleep (avr_t *a, avr_cycle_count_t howLong) {
  (void)a;
  (void)howLong;
}


/*
 * Drive the thermostat input D12 (PB4). Cooling: the RML10 pulls the pin low, which
 * overrides the internal pull-up. Otherwise the pin floats and only the firmware's
 * pull-up makes it read high. simavr re-applies an internal pull-up on every PORTB
 * write (the LED toggles PORTB), so a plain pin IRQ would be overwritten: the low
 * level is set as an "external" pin state, which simavr keeps.
 */
static void applyInput (void) {
  avr_ioport_external_t ext = { .name = 'B', .mask = inputCooling ? (1 << INPUT_BIT) : 0, .value = 0 };
  avr_ioctl (avr, AVR_IOCTL_IOPORT_SET_EXTERNAL ('B'), &ext);
  int pullup = (avr->data[0x25] >> INPUT_BIT) & 1;  // PORTB
  avr_raise_irq (avr_io_getirq (avr, AVR_IOCTL_IOPORT_GETIRQ ('B'), INPUT_BIT), inputCooling ? 0 : pullup);
}


/*
 * Drive the inputs with the stored values and restart the serial feeder. Needed after
 * every reset: avr_reset() clears the simulated port inputs and the cycle timers.
 */
static void applyInputs (void) {
  applyInput ();
  serialFeeding = 0;
  serialStart ();
}


/*
 * Create a fresh ATmega328P at 8 MHz, load the firmware ELF into its flash, hook the
 * outputs and the serial port and apply the idle inputs (no cooling request). EEPROM
 * starts erased (0xFF), so the firmware writes its default configuration. Called once
 * per scenario (each in its own process).
 * Returns 0 on success, -1 if the ELF cannot be read or simavr lacks the core.
 */
int board_init (const char *elfPath) {
  static elf_firmware_t fw;
  memset (&fw, 0, sizeof fw);
  if (elf_read_firmware (elfPath, &fw)) {
    fprintf (stderr, "cannot read firmware %s\n", elfPath);
    return -1;
  }
  avr = avr_make_mcu_by_name ("atmega328p");
  if (!avr) {
    fprintf (stderr, "simavr has no atmega328p core\n");
    return -1;
  }
  avr_init (avr);
  avr->sleep = noSleep;
  avr->log = LOG_WARNING;
  avr_load_firmware (avr, &fw);
  avr->frequency = SIM_FREQUENCY;
  avr->vcc = avr->avcc = avr->aref = 5000;

  avr_irq_register_notify (avr_io_getirq (avr, AVR_IOCTL_IOPORT_GETIRQ ('B'), LED_BIT), ledHook, NULL);
  avr_irq_register_notify (avr_io_getirq (avr, AVR_IOCTL_UART_GETIRQ ('0'), UART_IRQ_OUTPUT), uartHook, NULL);

  // keep simavr from echoing the serial output to the console
  uint32_t flags = 0;
  avr_ioctl (avr, AVR_IOCTL_UART_GET_FLAGS ('0'), &flags);
  flags &= ~AVR_UART_FLAG_STDIO;
  avr_ioctl (avr, AVR_IOCTL_UART_SET_FLAGS ('0'), &flags);

  cycleOffset = lastCycle = 0;
  resets = expectedResets = 0;
  ledLevel = 0; ledEdgeCycle = ledOnCycles = ledOffCycles = 0;
  serialCap = 65536;
  serialOut = malloc (serialCap);
  if (!serialOut) return -1;
  serialLen = 0;
  serialOut[0] = 0;
  serialInHead = serialInTail = 0;
  inputCooling = 0;
  applyInputs ();
  return 0;
}


/*
 * Simulate until board_cycle() reaches cycle; avr_run() executes one instruction (or one
 * sleep step) per call and runs the cycle timers (peripherals, serial feeder) due by then.
 * A reset is detected by avr->cycle going backwards: the cycle count is carried over
 * so the simulated time keeps increasing, and the inputs are applied again.
 * Returns 0, or -1 if the CPU crashed or stopped.
 */
int board_run_until (uint64_t cycle) {
  while (board_cycle () < cycle) {
    int state = avr_run (avr);
    if (state == cpu_Done || state == cpu_Crashed) {
      fprintf (stderr, "    CPU stopped (state %d) at %.3f s, pc 0x%04x\n",
               state, board_cycle () / (double)SIM_FREQUENCY, avr->pc);
      return -1;
    }
    if (avr->cycle < lastCycle) {  // avr_reset() sets the cycle counter to 0 (watchdog or reboot)
      cycleOffset += lastCycle;
      resets++;
      applyInputs ();
    }
    lastCycle = avr->cycle;
  }
  return 0;
}


/* Thermostat input D12: the RML10 pulls it low to request cooling, otherwise it floats (pull-up) */
void board_input (int cooling) {
  inputCooling = cooling;
  applyInput ();
}


/*
 * Compressor PWM on D11 (OC2A), read from the Timer2 and port registers:
 *   TCCR2A COM2A1:0 = 2 (non-inverting, set by analogWrite 1..254): value = OCR2A
 *   COM2A1:0 = 3 (inverting): value = 255 - OCR2A
 *   COM2A1:0 = 0 (analogWrite 0 and 255 use digitalWrite): value 0 or 255 from PORTB3
 *   frequency: F_CPU / (prescaler * 510) in phase correct mode (WGM 1), F_CPU /
 *   (prescaler * 256) in fast PWM mode (WGM 3), 0 for a constant level.
 * The registers define the waveform exactly on the chip. The pin waveform in simavr
 * does not: simavr drives OC pins of the phase correct modes like fast PWM (set on
 * overflow, clear on one compare match) and re-drives them from PORTB on port writes.
 */
void board_pwm (int *value, double *hz) {
  static const int prescaler[8] = { 0, 1, 8, 32, 64, 128, 256, 1024 };  // Timer2 CS22:0
  uint8_t tccr2a = avr->data[0xB0], tccr2b = avr->data[0xB1], ocr2a = avr->data[0xB3];
  uint8_t portb = avr->data[0x25], ddrb = avr->data[0x24];
  int com = (tccr2a >> 6) & 3;
  int wgm = (tccr2a & 3) | ((tccr2b >> 1) & 4);
  int div = prescaler[tccr2b & 7];

  *hz = 0;
  if (com == 2 || com == 3) {
    *value = com == 2 ? ocr2a : 255 - ocr2a;
    if (div && wgm == 1) *hz = (double)SIM_FREQUENCY / (div * 510.0);
    if (div && wgm == 3) *hz = (double)SIM_FREQUENCY / (div * 256.0);
  }
  else {
    *value = ((ddrb >> PWM_BIT) & 1) && ((portb >> PWM_BIT) & 1) ? 255 : 0;
  }
}


/* LED D13 */
int board_led (void) {
  return ledLevel;
}

uint64_t board_led_ms_since_edge (void) {
  return (board_cycle () - ledEdgeCycle) / (SIM_FREQUENCY / 1000);
}

void board_led_blink (uint64_t *onMs, uint64_t *offMs) {
  *onMs  = ledOnCycles  / (SIM_FREQUENCY / 1000);
  *offMs = ledOffCycles / (SIM_FREQUENCY / 1000);
}


/*
 * Queue a command line for the firmware's serial input, terminated with CR LF as
 * nastia-server's serial-command sends it (used by the Node-RED fridge flow)
 */
void board_serial_send (const char *line) {
  char buf[300];
  snprintf (buf, sizeof buf, "%s\r\n", line);
  for (const char *p = buf; *p; p++) {
    size_t next = (serialInHead + 1) % sizeof serialIn;
    if (next == serialInTail) break;  // queue full: drop the rest
    serialIn[serialInHead] = *p;
    serialInHead = next;
  }
  serialStart ();
}


/* Serial output: everything the firmware sent since power-up, and its current length */
size_t board_serial_mark (void) {
  return serialLen;
}

const char *board_serial_output (void) {
  return serialOut;
}


/*
 * Configuration of an Arduino pin, read from the port registers (DDRx, PORTx):
 * D0..D7 = PD0..7, D8..D13 = PB0..5, A0..A5 = PC0..5 (A6/A7 are analog only).
 * Returns PIN_INPUT, PIN_INPUT_PULLUP, PIN_OUTPUT, or -1 for an unknown pin name.
 */
int board_pin_mode (const char *pin) {
  int addrDdr, bit;
  if ((pin[0] == 'D' || pin[0] == 'd') && pin[1]) {
    int n = atoi (pin + 1);
    if (n < 0 || n > 13) return -1;
    if (n <= 7) { addrDdr = 0x2A; bit = n; }       // DDRD
    else        { addrDdr = 0x24; bit = n - 8; }   // DDRB
  }
  else if ((pin[0] == 'A' || pin[0] == 'a') && pin[1]) {
    int n = atoi (pin + 1);
    if (n < 0 || n > 5) return -1;
    addrDdr = 0x27; bit = n;                       // DDRC
  }
  else return -1;
  int ddr  = (avr->data[addrDdr] >> bit) & 1;
  int port = (avr->data[addrDdr + 1] >> bit) & 1;  // PORTx follows DDRx in the data space
  if (ddr) return PIN_OUTPUT;
  return port ? PIN_INPUT_PULLUP : PIN_INPUT;
}


/* Pointer into the live simulated EEPROM (writes take effect at once); NULL on error */
static uint8_t *eepromLive (void) {
  avr_eeprom_desc_t d = { .ee = NULL, .offset = 0, .size = EEPROM_SIZE };
  if (avr_ioctl (avr, AVR_IOCTL_EEPROM_GET, &d) != 0) return NULL;
  return d.ee;
}


/* Write the 1 KB EEPROM image to a file (scenario command "eeprom save"); 0 on success */
int board_eeprom_save (const char *path) {
  uint8_t *ee = eepromLive ();
  if (!ee) return -1;
  FILE *f = fopen (path, "wb");
  if (!f) return -1;
  size_t n = fwrite (ee, 1, EEPROM_SIZE, f);
  fclose (f);
  return n == EEPROM_SIZE ? 0 : -1;
}


/*
 * Replace the EEPROM with a 1 KB image from a file (scenario command "eeprom load").
 * The firmware reads its configuration at boot, so a reboot usually follows. 0 on success.
 */
int board_eeprom_load (const char *path) {
  uint8_t *ee = eepromLive ();
  if (!ee) return -1;
  FILE *f = fopen (path, "rb");
  if (!f) return -1;
  size_t n = fread (ee, 1, EEPROM_SIZE, f);
  fclose (f);
  return n == EEPROM_SIZE ? 0 : -1;
}


/*
 * Byte offsets of the Nvm_t fields in EEPROM (fridge-controller.ino, stored at address 0;
 * packed, no padding on the AVR). boot.scn checks every default value, which catches a
 * wrong offset. If Nvm_t changes, update this table.
 */
static const struct { const char *name; int offset; int size; int isSigned; } nvmLayout[] = {
  { "magicWord",         0, 4, 0 },
  { "minOnDurationM",    4, 1, 0 }, { "minOffDurationM",   5, 1, 0 },
  { "minRpmPwm",         6, 1, 0 }, { "maxRpmPwm",         7, 1, 0 },
  { "traceLevel",        8, 1, 0 },
  { "speedTargetDuty",   9, 1, 0 }, { "speedHysteresis",  10, 1, 0 }, { "speedAdjustRate",  11, 1, 0 },
  { "defrostStartRt",   12, 1, 0 }, { "defrostMaxDc",     13, 1, 0 }, { "defrostDurationM", 14, 1, 1 },
  { "dutyMeasSamples",  15, 1, 0 },
  { "crc",              20, 4, 0 },
};
#define NVM_SIZE        24
#define NVM_CRC_OFFSET  20


/* CRC-32 of the Nvm_t bytes before the crc field: same algorithm as crcCalc () in src/MathMf */
static uint32_t nvmCrc (const uint8_t *buf) {
  static const uint32_t table[16] = {
    0x00000000, 0x1db71064, 0x3b6e20c8, 0x26d930ac,
    0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
    0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c,
    0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c
  };
  uint32_t crc = ~0u;
  for (int i = 0; i < NVM_CRC_OFFSET; i++) {
    crc = table[(crc ^ buf[i]) & 0x0f] ^ (crc >> 4);
    crc = table[(crc ^ (buf[i] >> 4)) & 0x0f] ^ (crc >> 4);
    crc = ~crc;
  }
  return crc;
}


/* Little endian field value */
static uint32_t getLe (const uint8_t *p, int size) {
  uint32_t v = 0;
  for (int b = 0; b < size; b++) v |= (uint32_t)p[b] << (8 * b);
  return v;
}

static void putLe (uint8_t *p, int size, uint32_t v) {
  for (int b = 0; b < size; b++) p[b] = (uint8_t)(v >> (8 * b));
}


/* Index of an Nvm_t field in nvmLayout, -1 if unknown */
static int nvmField (const char *name) {
  for (size_t i = 0; i < sizeof nvmLayout / sizeof nvmLayout[0]; i++) {
    if (!strcmp (nvmLayout[i].name, name)) return (int)i;
  }
  return -1;
}


/*
 * Patch an Nvm_t field in EEPROM (scenario command "nvm"). With fixCrc the stored CRC
 * is recomputed so the firmware accepts the change; without it the CRC check fails.
 * The firmware reads the EEPROM at boot and at every compressor start (CRC check).
 * Returns 0 ok, -1 EEPROM not accessible, -3 unknown name.
 */
int board_nvm_write (const char *name, int32_t value, int fixCrc) {
  uint8_t *ee = eepromLive ();
  if (!ee) return -1;
  int i = nvmField (name);
  if (i < 0) return -3;
  putLe (ee + nvmLayout[i].offset, nvmLayout[i].size, (uint32_t)value);
  if (fixCrc && strcmp (name, "crc")) putLe (ee + NVM_CRC_OFFSET, 4, nvmCrc (ee));
  return 0;
}


/* Read an Nvm_t field from EEPROM (scenario command "expect nvm"). 0 ok, -1, -3 as above */
int board_nvm_read (const char *name, int32_t *value) {
  uint8_t *ee = eepromLive ();
  if (!ee) return -1;
  int i = nvmField (name);
  if (i < 0) return -3;
  uint32_t v = getLe (ee + nvmLayout[i].offset, nvmLayout[i].size);
  *value = nvmLayout[i].isSigned ? (int32_t)(int8_t)v : (int32_t)v;
  return 0;
}


/* The CRC stored in EEPROM matches the Nvm_t contents */
int board_nvm_crc_ok (void) {
  uint8_t *ee = eepromLive ();
  return ee && getLe (ee + NVM_CRC_OFFSET, 4) == nvmCrc (ee) && NVM_SIZE == NVM_CRC_OFFSET + 4;
}


/*
 * Power-on reset that keeps the EEPROM (scenario command "reboot"). avr_reset() clears
 * the cycle counter, IO registers and cycle timers; the EEPROM is saved and restored
 * around it to be safe, and the reset is counted as expected (not a watchdog or crash).
 */
void board_reboot (void) {
  uint8_t buf[EEPROM_SIZE];
  uint8_t *ee = eepromLive ();
  if (ee) memcpy (buf, ee, EEPROM_SIZE);
  cycleOffset += avr->cycle;
  expectedResets++;
  resets++;
  avr_reset (avr);
  lastCycle = avr->cycle;
  ee = eepromLive ();
  if (ee) memcpy (ee, buf, EEPROM_SIZE);
  applyInputs ();
}
