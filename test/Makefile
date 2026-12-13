#
# Regression tests for the Fridge Controller firmware
#
# Targets:
#   make -C test          system tests (what `make test` in the repo root runs,
#                         without building the firmware)
#   make -C test system   system tests: firmware ELF on simulated ATmega328P (simavr)
#   make -C test issues   open issues (sim/scenarios/issues): each scenario describes the
#                         expected behaviour and fails until its issue is fixed
# Repo root equivalent: make test (builds the firmware first).
#   make -C test clean    remove test build output
#
# Options:
#   make -C test system SCENARIOS=sim/scenarios/boot.scn run selected scenarios
#   make -C test system VERBOSE=1                        trace every scenario command
#   make -C test system JOBS=1                           scenarios run at once (default: number of CPUs)
#   make -C test system FIRMWARE_ELF=<file>              test another firmware build
#
# The system tests run the firmware ELF as built (`make` in the repo root;
# `make test` in the root builds it first),
# the simavr submodule (`git submodule update --init test/sim/simavr`)
# and libelf (`brew install libelf`). simavr bundles the AVR register headers
# it needs; a Homebrew simavr package is not used.
#

BUILD        := build
FIRMWARE_ELF ?= ../build-pro-8MHzatmega328/fridge-controller.elf
BREW_PREFIX  := $(shell brew --prefix 2>/dev/null || echo /usr/local)
SIMAVR_SRC   := sim/simavr
SIMAVR_COPY  := $(BUILD)/simavr
SIMAVR_LIB   := $(BUILD)/libsimavr.a
SIM_SRCS     := $(wildcard sim/*.c)
SIM_BIN      := $(BUILD)/fridge-sim
SIM_CFLAGS   := -std=gnu11 -O2 -g -Wall -Wextra -Werror \
                -I$(SIMAVR_COPY)/simavr/sim -I$(SIMAVR_COPY)/simavr -I$(BREW_PREFIX)/include
SIM_LDFLAGS  := -L$(BREW_PREFIX)/lib -lelf
SCENARIOS    ?= $(sort $(wildcard sim/scenarios/*.scn))
ISSUE_SCENARIOS ?= $(sort $(wildcard sim/scenarios/issues/*.scn))
SIM_RUN       = ./$(SIM_BIN) $(if $(VERBOSE),-v) $(if $(JOBS),-j $(JOBS)) $(FIRMWARE_ELF)

.PHONY: all system issues clean

all: system

system: $(SIM_BIN) $(FIRMWARE_ELF)
	$(SIM_RUN) $(SCENARIOS)

issues: $(SIM_BIN) $(FIRMWARE_ELF)
	@if [ -z "$(ISSUE_SCENARIOS)" ]; then echo "No open issue scenarios in sim/scenarios/issues/"; \
	else $(SIM_RUN) $(ISSUE_SCENARIOS); fi

$(FIRMWARE_ELF):
	@echo "Firmware not built: run 'make' in the repository root first" && false

# simavr from the submodule (fork with the timer fixes), built in a copy so that
# the build output stays in build/; rebuilt when a simavr source changes
# (also after a submodule update)
SIMAVR_DEPS := $(wildcard $(SIMAVR_SRC)/simavr/sim/*.[ch] $(SIMAVR_SRC)/simavr/cores/*.[ch])
$(SIMAVR_LIB): $(SIMAVR_DEPS) | $(BUILD)
	@test -f $(SIMAVR_SRC)/Makefile || (echo "simavr submodule missing: git submodule update --init test/sim/simavr" && false)
	rm -rf $(SIMAVR_COPY)
	mkdir -p $(SIMAVR_COPY)
	cp -R $(SIMAVR_SRC)/simavr $(SIMAVR_SRC)/Makefile.common $(SIMAVR_COPY)/
	$(MAKE) -C $(SIMAVR_COPY)/simavr RELEASE=1 HOMEBREW_PREFIX=$(BREW_PREFIX) config libsimavr
	cp $(SIMAVR_COPY)/simavr/obj-*/libsimavr.a $@

$(SIM_BIN): $(SIM_SRCS) sim/sim.h $(SIMAVR_LIB)
	$(CC) $(SIM_CFLAGS) -o $@ $(SIM_SRCS) $(SIMAVR_LIB) $(SIM_LDFLAGS)

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD)
