/*
 * Fridge Controller system test harness: scenario runner
 *
 * Usage: fridge-sim [-v] [-j jobs] <firmware.elf> <scenario.scn>...
 * Each scenario runs in its own process on a freshly powered-up simulator with
 * blank EEPROM; up to <jobs> scenarios (default: number of CPUs) run in parallel.
 * Exit code 0 if all scenarios pass. See test/README.md for the commands.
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
#include <time.h>
#include <stdarg.h>
#include <unistd.h>
#include <sys/wait.h>
#include "sim.h"

#define MAX_TOKENS     24
#define MAX_JOBS       32
#define CYCLES_PER_MS  (SIM_FREQUENCY / 1000)
#define POLL_MS        100    // "run until" polling interval
#define REPLY_MAX_MS   5000   // time allowed for a reply to "c 30"

static int    verbose;     // -v: print every command with the simulated time
static size_t serialMark;  // serial output position at the last "send": checks look from here


/* Position in the scenario file, for error messages, and the raw line for text arguments */
typedef struct {
  const char *file;
  int         line;
  const char *raw;                 // the line as written (comment removed)
  int         tokStart[MAX_TOKENS];  // offset of each token in raw
  int         tokEnd[MAX_TOKENS];    // offset after each token
} Ctx;


/* Simulated time since power-up as "h:mm:ss.mmm" */
static void simTime (char *out, size_t n) {
  uint64_t ms = board_ms ();
  snprintf (out, n, "%llu:%02llu:%02llu.%03llu", (unsigned long long)(ms / 3600000),
            (unsigned long long)(ms / 60000 % 60), (unsigned long long)(ms / 1000 % 60),
            (unsigned long long)(ms % 1000));
}


/*
 * Report a failed command: "file:line: [t=...] message". fmt takes exactly two %s
 * arguments (pass "" for unused ones). Always returns -1, which ends the scenario.
 */
static int fail (const Ctx *c, const char *fmt, const char *a, const char *b) {
  char t[32];
  simTime (t, sizeof t);
  printf ("    %s:%d: [t=%s] ", c->file, c->line, t);
  printf (fmt, a, b);
  printf ("\n");
  return -1;
}


/* "250ms", "5s", "3min", "1h" -> milliseconds; -1 on error */
static long long parseDuration (const char *s) {
  char *end;
  double v = strtod (s, &end);
  if (end == s) return -1;
  if (!strcmp (end, "ms"))  return (long long)v;
  if (!strcmp (end, "s"))   return (long long)(v * 1000);
  if (!strcmp (end, "min")) return (long long)(v * 60000);
  if (!strcmp (end, "h"))   return (long long)(v * 3600000);
  return -1;
}


/* Decimal integer; returns 0 and sets *v, -1 if s is not a number */
static int parseInt (const char *s, long *v) {
  char *end;
  *v = strtol (s, &end, 10);
  return (end == s || *end) ? -1 : 0;
}


/*
 * The text of tokens from..to-1 as written in the scenario line, spaces included,
 * without surrounding double quotes: the text of "send" and "expect serial".
 */
static void joinText (const Ctx *c, int from, int to, char *out, size_t n) {
  size_t len = (size_t)(c->tokEnd[to - 1] - c->tokStart[from]);
  if (len >= n) len = n - 1;
  memcpy (out, c->raw + c->tokStart[from], len);
  out[len] = 0;
  if (len >= 2 && out[0] == '"' && out[len - 1] == '"') {
    memmove (out, out + 1, len - 2);
    out[len - 2] = 0;
  }
}


/* Simulate ms milliseconds; 0, or -1 if the CPU stopped */
static int runMs (long long ms) {
  return board_run_until (board_cycle () + (uint64_t)ms * CYCLES_PER_MS);
}


/* Serial output since the last "send" contains text */
static int serialHas (const char *text) {
  return strstr (board_serial_output () + serialMark, text) != NULL;
}


/* Queue a line for the firmware and look for replies after it */
static void sendLine (const char *line) {
  serialMark = board_serial_mark ();
  board_serial_send (line);
}


/* Skip JSON whitespace */
static const char *skipWs (const char *p) {
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  return p;
}


/*
 * Parse text as exactly one flat JSON object with string keys and integer values,
 * whitespace allowed around it and nothing else. This is what the Node-RED fridge
 * flow needs: serial-command returns all the output after a command, and the flow
 * runs JSON.parse () on it. If key is not NULL, its value is stored in *value.
 * Returns 0 ok, -1 not such an object, -3 key not found.
 */
static int parseReply (const char *text, const char *key, long *value) {
  const char *p = skipWs (text);
  int found = 0;
  if (*p++ != '{') return -1;
  p = skipWs (p);
  if (*p == '}') p++;
  else {
    for (;;) {
      if (*p++ != '"') return -1;
      const char *k = p;
      while (*p && *p != '"' && *p != '\\') p++;
      if (*p != '"') return -1;
      size_t klen = (size_t)(p - k);
      p = skipWs (p + 1);
      if (*p++ != ':') return -1;
      p = skipWs (p);
      char *end;
      long v = strtol (p, &end, 10);
      if (end == p || *p == '+') return -1;
      p = skipWs (end);
      if (key && strlen (key) == klen && !strncmp (k, key, klen)) {
        *value = v;
        found = 1;
      }
      if (*p == ',') { p = skipWs (p + 1); continue; }
      if (*p++ == '}') break;
      return -1;
    }
  }
  if (*skipWs (p)) return -1;
  return key && !found ? -3 : 0;
}


/*
 * Wait for the reply to the last command: until the output since the "send" contains
 * a closing brace, then 600 ms more (serial-command reads until the port has been quiet
 * for 0.5 s), so that any trailing output is part of the reply.
 * Returns the reply text, or NULL if the CPU stopped or no reply came within REPLY_MAX_MS.
 */
static const char *waitReply (void) {
  uint64_t end = board_cycle () + (uint64_t)REPLY_MAX_MS * CYCLES_PER_MS;
  while (!strchr (board_serial_output () + serialMark, '}')) {
    if (board_cycle () >= end || runMs (10)) return NULL;
  }
  if (runMs (600)) return NULL;
  return board_serial_output () + serialMark;
}


/*
 * Ask the firmware for its status ("c 30") and read the integer value of key from the
 * reply, which must be a valid JSON object. Returns 0 ok, -2 no reply (or CPU stopped),
 * -1 the reply is not a flat JSON object, -3 key not found.
 */
static int statusValue (const char *key, long *value) {
  sendLine ("c 30");
  const char *reply = waitReply ();
  if (!reply) return -2;
  return parseReply (reply, key, value);
}


/*
 * Execute one scenario command (argv[0]) with its arguments; the command reference is
 * in test/README.md. Commands either drive the simulation (run, input, send, nvm, ...)
 * or check its state (expect ...; run until ... max is a check too).
 * Returns 0 to continue with the next line, -1 if the scenario fails here.
 */
static int execute (const Ctx *c, int argc, char **argv) {
  const char *cmd = argv[0];
  char text[512], a[32], b[32];
  long lo, hi;
  int pwm;
  double hz;

  // run <duration> | run until compressor on|off | pwm <min> <max> | serial <text> [max <duration>]
  if (!strcmp (cmd, "run")) {
    if (argc >= 3 && !strcmp (argv[1], "until")) {
      int n = argc;
      long long max = 600000;
      if (n >= 5 && !strcmp (argv[n - 2], "max")) {
        max = parseDuration (argv[n - 1]);
        if (max < 0) return fail (c, "bad duration '%s'%s", argv[n - 1], "");
        n -= 2;
      }
      uint64_t end = board_cycle () + (uint64_t)max * CYCLES_PER_MS;
      if (n == 4 && !strcmp (argv[2], "compressor")) {
        int want = !strcmp (argv[3], "on");
        for (;;) {
          board_pwm (&pwm, &hz);
          if ((pwm > 0) == want) return 0;
          if (board_cycle () >= end) return fail (c, "timeout waiting for compressor %s%s", argv[3], "");
          if (runMs (POLL_MS)) return -1;
        }
      }
      if (n == 5 && !strcmp (argv[2], "pwm")) {
        if (parseInt (argv[3], &lo) || parseInt (argv[4], &hi)) return fail (c, "usage: run until pwm <min> <max> [max <duration>]%s%s", "", "");
        for (;;) {
          board_pwm (&pwm, &hz);
          if (pwm >= lo && pwm <= hi) return 0;
          if (board_cycle () >= end) {
            snprintf (a, sizeof a, "%d", pwm);
            return fail (c, "timeout waiting for pwm in range, last pwm %s%s", a, "");
          }
          if (runMs (POLL_MS)) return -1;
        }
      }
      if (n >= 4 && !strcmp (argv[2], "serial")) {
        joinText (c, 3, n, text, sizeof text);
        for (;;) {
          if (serialHas (text)) return 0;
          if (board_cycle () >= end) return fail (c, "timeout waiting for serial output \"%s\"%s", text, "");
          if (runMs (10)) return -1;
        }
      }
      return fail (c, "usage: run until compressor on|off | pwm <min> <max> | serial <text> [max <duration>]%s%s", "", "");
    }
    if (argc != 2) return fail (c, "usage: run <duration> | run until ...%s%s", "", "");
    long long ms = parseDuration (argv[1]);
    if (ms < 0) return fail (c, "bad duration '%s'%s", argv[1], "");
    return runMs (ms);
  }

  // expect ...: the checkpoints
  if (!strcmp (cmd, "expect") && argc >= 2) {
    const char *what = argv[1];

    if (argc == 3 && !strcmp (what, "compressor")) {
      int want = !strcmp (argv[2], "on");
      board_pwm (&pwm, &hz);
      if ((pwm > 0) == want) return 0;
      snprintf (a, sizeof a, "%d", pwm);
      return fail (c, "expected compressor %s, pwm is %s", argv[2], a);
    }

    if ((argc == 3 || argc == 4) && !strcmp (what, "pwm")) {
      if (parseInt (argv[2], &lo) || (argc == 4 && parseInt (argv[3], &hi))) return fail (c, "usage: expect pwm <min> [<max>]%s%s", "", "");
      if (argc == 3) hi = lo;
      board_pwm (&pwm, &hz);
      if (verbose) printf ("    pwm %d, %.1f Hz\n", pwm, hz);
      if (pwm >= lo && pwm <= hi) return 0;
      snprintf (a, sizeof a, "%d", pwm);
      return fail (c, "pwm %s outside the expected range%s", a, "");
    }

    if (argc == 4 && !strcmp (what, "pwm-frequency")) {
      board_pwm (&pwm, &hz);
      if (hz >= atof (argv[2]) && hz <= atof (argv[3])) return 0;
      snprintf (a, sizeof a, "%.1f", hz);
      return fail (c, "pwm frequency %s Hz outside the expected range%s", a, "");
    }

    // expect led on|off: steady for at least 3 s; expect led blink <on ms> <off ms>: +-10%
    if (argc == 3 && !strcmp (what, "led")) {
      int want = !strcmp (argv[2], "on");
      if (board_led () == want && board_led_ms_since_edge () >= 3000) return 0;
      return fail (c, "expected led steady %s%s", argv[2], "");
    }
    if (argc == 5 && !strcmp (what, "led") && !strcmp (argv[2], "blink")) {
      uint64_t on, off;
      board_led_blink (&on, &off);
      double wantOn = atof (argv[3]), wantOff = atof (argv[4]);
      if (board_led_ms_since_edge () < 2 * (wantOn + wantOff) &&
          on >= wantOn * 0.9 && on <= wantOn * 1.1 && off >= wantOff * 0.9 && off <= wantOff * 1.1) return 0;
      snprintf (a, sizeof a, "%llu", (unsigned long long)on);
      snprintf (b, sizeof b, "%llu", (unsigned long long)off);
      return fail (c, "led blinks %s ms on / %s ms off (or stopped)", a, b);
    }

    if (argc >= 3 && (!strcmp (what, "serial") || !strcmp (what, "no-serial"))) {
      joinText (c, 2, argc, text, sizeof text);
      int want = !strcmp (what, "serial");
      if (serialHas (text) == want) return 0;
      return fail (c, want ? "serial output does not contain \"%s\"%s" : "serial output contains \"%s\"%s", text, "");
    }

    if ((argc == 4 || argc == 5) && !strcmp (what, "status")) {
      if (parseInt (argv[3], &lo) || (argc == 5 && parseInt (argv[4], &hi))) return fail (c, "usage: expect status <key> <min> [<max>]%s%s", "", "");
      if (argc == 4) hi = lo;
      long value;
      int rv = statusValue (argv[2], &value);
      if (rv == -2) return fail (c, "no reply to c 30%s%s", "", "");
      if (rv == -1) return fail (c, "reply to c 30 is not a JSON object:\n%s%s", board_serial_output () + serialMark, "");
      if (rv == -3) return fail (c, "status has no key \"%s\"%s", argv[2], "");
      if (verbose) printf ("    status %s = %ld\n", argv[2], value);
      if (value >= lo && value <= hi) return 0;
      snprintf (a, sizeof a, "%ld", value);
      return fail (c, "status %s is %s, outside the expected range", argv[2], a);
    }

    // expect reply <key> <min> [<max>]: the reply to the last "send" is exactly one JSON
    // object (what the Node-RED flow parses) and key is in the range
    if ((argc == 4 || argc == 5) && !strcmp (what, "reply")) {
      if (parseInt (argv[3], &lo) || (argc == 5 && parseInt (argv[4], &hi))) return fail (c, "usage: expect reply <key> <min> [<max>]%s%s", "", "");
      if (argc == 4) hi = lo;
      const char *reply = waitReply ();
      if (!reply) return fail (c, "no reply%s%s", "", "");
      long value;
      int rv = parseReply (reply, argv[2], &value);
      if (rv == -1) return fail (c, "reply is not a JSON object:\n%s%s", reply, "");
      if (rv == -3) return fail (c, "reply has no key \"%s\":\n%s", argv[2], reply);
      if (value >= lo && value <= hi) return 0;
      snprintf (a, sizeof a, "%ld", value);
      return fail (c, "reply %s is %s, outside the expected range", argv[2], a);
    }

    if ((argc == 4 || argc == 5) && !strcmp (what, "nvm")) {
      if (parseInt (argv[3], &lo) || (argc == 5 && parseInt (argv[4], &hi))) return fail (c, "usage: expect nvm <field> <min> [<max>]%s%s", "", "");
      if (argc == 4) hi = lo;
      int32_t value;
      int rv = board_nvm_read (argv[2], &value);
      if (rv == -3) return fail (c, "nvm %s: unknown field (see nvmLayout in board.c)%s", argv[2], "");
      if (rv) return fail (c, "nvm %s: EEPROM not accessible%s", argv[2], "");
      if (value >= lo && value <= hi) return 0;
      snprintf (a, sizeof a, "%ld", (long)value);
      return fail (c, "nvm %s in EEPROM is %s, outside the expected range", argv[2], a);
    }

    if (argc == 3 && !strcmp (what, "nvm-crc")) {
      int want = !strcmp (argv[2], "ok");
      if (board_nvm_crc_ok () == want) return 0;
      return fail (c, "expected the EEPROM CRC to be %s%s", argv[2], "");
    }

    if (argc == 4 && !strcmp (what, "pin")) {
      // pin configuration from DDRx/PORTx: unused pins must be input-pullup (no floating inputs)
      static const char *names[] = { "input", "input-pullup", "output" };
      int mode = board_pin_mode (argv[2]);
      if (mode < 0) return fail (c, "unknown pin '%s' (D0..D13, A0..A5)%s", argv[2], "");
      if (!strcmp (argv[3], names[mode])) return 0;
      return fail (c, "expected pin %s to be %s", argv[2], argv[3]);
    }
  }
  if (!strcmp (cmd, "expect")) {
    return fail (c, "usage: expect compressor on|off | pwm <min> [<max>] | pwm-frequency <min> <max> | led on|off | led blink <on> <off> | serial <text> | no-serial <text> | status <key> <min> [<max>] | reply <key> <min> [<max>] | nvm <field> <min> [<max>] | nvm-crc ok|bad | pin <pin> <mode>%s%s", "", "");
  }

  // input on|off: thermostat (RML10) requests cooling or not
  if (!strcmp (cmd, "input")) {
    if (argc != 2 || (strcmp (argv[1], "on") && strcmp (argv[1], "off"))) return fail (c, "usage: input on|off%s%s", "", "");
    board_input (!strcmp (argv[1], "on"));
    return 0;
  }

  // send <text>: a command line for the CLI; later serial checks look at the output after it
  if (!strcmp (cmd, "send")) {
    if (argc < 2) return fail (c, "usage: send <command line>%s%s", "", "");
    joinText (c, 1, argc, text, sizeof text);
    sendLine (text);
    return 0;
  }

  // mark: later serial checks look only at the output from now on (like after a "send")
  if (!strcmp (cmd, "mark")) {
    serialMark = board_serial_mark ();
    return 0;
  }

  // nvm <field> <value> [nocrc]: patch the EEPROM; read at the next boot or compressor start
  if (!strcmp (cmd, "nvm")) {
    long v;
    if ((argc != 3 && argc != 4) || parseInt (argv[2], &v) || (argc == 4 && strcmp (argv[3], "nocrc"))) {
      return fail (c, "usage: nvm <Nvm_t field> <value> [nocrc]%s%s", "", "");
    }
    int rv = board_nvm_write (argv[1], (int32_t)v, argc == 3);
    if (rv == -3) return fail (c, "nvm %s: unknown field (see nvmLayout in board.c)%s", argv[1], "");
    if (rv) return fail (c, "nvm %s failed%s", argv[1], "");
    return 0;
  }

  if (!strcmp (cmd, "eeprom")) {
    if (argc != 3) return fail (c, "usage: eeprom save|load <file>%s%s", "", "");
    int rv = !strcmp (argv[1], "save") ? board_eeprom_save (argv[2]) : board_eeprom_load (argv[2]);
    if (rv) return fail (c, "eeprom %s %s failed", argv[1], argv[2]);
    return 0;
  }

  if (!strcmp (cmd, "reboot")) {
    board_reboot ();
    return 0;
  }

  // print: debugging aid, no check
  if (!strcmp (cmd, "print")) {
    board_pwm (&pwm, &hz);
    uint64_t on, off;
    board_led_blink (&on, &off);
    simTime (a, sizeof a);
    printf ("    %s:%d: [t=%s] pwm %d (%.1f Hz), led %d (last %llu/%llu ms)\n", c->file, c->line, a, pwm, hz,
            board_led (), (unsigned long long)on, (unsigned long long)off);
    if (argc == 2 && !strcmp (argv[1], "serial")) printf ("%s\n", board_serial_output () + serialMark);
    return 0;
  }

  return fail (c, "unknown command '%s'%s", cmd, "");
}


/*
 * Run one scenario file on a fresh simulator: execute its lines until the end or the
 * first failure ('#' starts a comment), then check the invariant of every scenario
 * (no unexpected reset). Prints one "ok"/"FAIL" line with the simulated and wall-clock
 * time. Returns 0 if the scenario passed.
 */
static int runScenario (const char *elf, const char *path) {
  FILE *f = fopen (path, "r");
  if (!f) {
    printf ("FAIL  %s (cannot open)\n", path);
    return -1;
  }
  if (board_init (elf)) {
    fclose (f);
    printf ("FAIL  %s (cannot start simulator)\n", path);
    return -1;
  }

  const char *name = strrchr (path, '/') ? strrchr (path, '/') + 1 : path;
  clock_t t0 = clock ();
  char line[512], raw[512];
  Ctx c;
  memset (&c, 0, sizeof c);
  c.file = name;
  c.raw  = raw;
  int rv = 0;

  while (rv == 0 && fgets (line, sizeof line, f)) {
    c.line++;
    char *hash = strchr (line, '#');
    if (hash) *hash = 0;
    memcpy (raw, line, sizeof raw);
    char *argv[MAX_TOKENS];
    int argc = 0;
    for (char *tok = strtok (line, " \t\r\n"); tok && argc < MAX_TOKENS; tok = strtok (NULL, " \t\r\n")) {
      c.tokStart[argc] = (int)(tok - line);
      c.tokEnd[argc]   = c.tokStart[argc] + (int)strlen (tok);
      argv[argc++] = tok;
    }
    if (argc == 0) continue;
    if (verbose) {
      char t[32];
      simTime (t, sizeof t);
      printf ("    %s:%d: [t=%s] %s\n", name, c.line, t, argv[0]);
    }
    rv = execute (&c, argc, argv);
  }
  fclose (f);

  // invariant checked after every scenario
  if (rv == 0 && board_unexpected_resets ()) {
    char n[16];
    snprintf (n, sizeof n, "%d", board_unexpected_resets ());
    rv = fail (&c, "unexpected reset(s): %s%s", n, "");
  }

  double wall = (double)(clock () - t0) / CLOCKS_PER_SEC;
  printf ("%s  %s (simulated %.0f s in %.1f s)\n", rv ? "FAIL" : "ok  ", name, board_ms () / 1000.0, wall);
  return rv;
}


/* simavr logger: drop its info and debug output ("Loaded N bytes of Flash data") */
static void quietLogger (avr_t *avr, const int level, const char *format, va_list ap) {
  (void)avr;
  if (level <= LOG_WARNING) vfprintf (stderr, format, ap);
}


/* Scenario in a child process, its output collected in a temporary file */
typedef struct {
  pid_t pid;
  FILE *out;
} Job;


/* Wait for any running scenario, copy its output to stdout; returns 0 if it passed */
static int finishJob (Job pool[], int poolSize) {
  int status = 0;
  pid_t pid = wait (&status);
  for (int s = 0; s < poolSize; s++) {
    if (pool[s].pid != pid) continue;
    rewind (pool[s].out);
    char buf[4096];
    size_t n;
    while ((n = fread (buf, 1, sizeof buf, pool[s].out)) > 0) fwrite (buf, 1, n, stdout);
    fclose (pool[s].out);
    pool[s].pid = 0;
    break;
  }
  return WIFEXITED (status) && WEXITSTATUS (status) == 0 ? 0 : -1;
}


/*
 * fridge-sim [-v] [-j jobs] <firmware.elf> <scenario.scn>...
 * Runs every scenario in its own child process (fork), at most <jobs> at a time.
 * A child's output goes to a temporary file and is printed when it finishes, so the
 * output of parallel scenarios does not interleave. Exit code 0 if all passed,
 * 1 if any failed, 2 on a usage or system error.
 */
int main (int argc, char **argv) {
  int jobs = (int)sysconf (_SC_NPROCESSORS_ONLN);
  int opt;
  while ((opt = getopt (argc, argv, "vj:")) != -1) {
    if (opt == 'v') verbose = 1;
    else if (opt == 'j') jobs = atoi (optarg);
    else return 2;
  }
  if (argc - optind < 2) {
    fprintf (stderr, "usage: %s [-v] [-j jobs] <firmware.elf> <scenario.scn>...\n", argv[0]);
    return 2;
  }
  if (jobs < 1) jobs = 1;
  if (jobs > MAX_JOBS) jobs = MAX_JOBS;
  setvbuf (stdout, NULL, _IOLBF, 0);  // show progress per scenario also when piped
  avr_global_logger_set (quietLogger);

  const char *elf = argv[optind];
  int total = argc - optind - 1, failed = 0, next = 0, running = 0;
  Job pool[MAX_JOBS];
  memset (pool, 0, sizeof pool);
  time_t t0 = time (NULL);

  // each scenario runs in its own process: a fresh simulator, and the scenarios run in parallel
  while (next < total || running > 0) {
    if (next < total && running < jobs) {
      int slot = 0;
      while (pool[slot].pid) slot++;
      FILE *out = tmpfile ();
      if (!out) { perror ("tmpfile"); return 2; }
      fflush (stdout);
      pid_t pid = fork ();
      if (pid < 0) { perror ("fork"); return 2; }
      if (pid == 0) {
        dup2 (fileno (out), STDOUT_FILENO);
        dup2 (fileno (out), STDERR_FILENO);
        int rv = runScenario (elf, argv[optind + 1 + next]);
        fflush (stdout);
        fflush (stderr);
        _exit (rv ? 1 : 0);
      }
      pool[slot].pid = pid;
      pool[slot].out = out;
      next++;
      running++;
    }
    else {
      if (finishJob (pool, jobs)) failed++;
      running--;
    }
  }

  printf ("\n%d scenarios, %d passed, %d failed (%ld s)\n", total, total - failed, failed, (long)(time (NULL) - t0));
  return failed ? 1 : 0;
}
