# Host-side test harness for the DRUM_ENGINE_CAPTURE voice ports (crash,
# crash shiny, kick beef, kick live, snare real, snare roomy). Compiles the
# real firmware sources straight against inc/drum_voice.h -- no stubs,
# since that header is pure standard C.
#
# Usage:
#   make          # build drumtest_capture
#   make run      # build + run, dumping WAVs into ./out/
#   make compare  # build + run + spectral spot check vs py_wt_capture_*.wav
#   make arm      # cross-compile-only check with arm-none-eabi-gcc
#   make clean

CC      ?= clang
CXX     ?= clang++
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu11
CXXFLAGS?= -O2 -g -Wall -Wextra -std=c++17
INCLUDES = -I ../../inc

SRC_DIR = ../../src
HDRS    = ../../inc/drum_voice.h ../../inc/drum_shared_filter.h \
          ../../inc/drum_capture_dsp.h \
          ../../inc/drum_capture_data/capture_crash.h \
          ../../inc/drum_capture_data/capture_crash_shiny.h \
          ../../inc/drum_capture_data/capture_kick_beef.h \
          ../../inc/drum_capture_data/capture_kick_live.h \
          ../../inc/drum_capture_data/capture_snare_real.h \
          ../../inc/drum_capture_data/capture_snare_roomy.h

VOICES = drum_voice_capture_crash drum_voice_capture_crash_shiny \
         drum_voice_capture_kick_beef drum_voice_capture_kick_live \
         drum_voice_capture_snare_real drum_voice_capture_snare_roomy

SUPPORT = drum_capture_dsp drum_shared_filter

OBJS = $(addprefix build/,$(addsuffix .o,$(VOICES) $(SUPPORT))) build/test_main.o

BIN = drumtest_capture

ARM_CC     ?= $(HOME)/arm-gnu-toolchain/bin/arm-none-eabi-gcc
ARM_CFLAGS ?= -mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard \
              -O2 -Wall -Wextra -std=gnu11

all: $(BIN)

$(BIN): $(OBJS)
	$(CXX) $(OBJS) -o $@ -lm

build:
	mkdir -p build out

build/%.o: $(SRC_DIR)/%.c $(HDRS) | build
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

build/test_main.o: test_main.cpp wav_io.hpp $(HDRS) | build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

run: $(BIN)
	./$(BIN) out

# Onset-spectrum spot check against the py_wt_capture_*.wav reference renders.
compare: run
	python3 compare_to_python.py

# Compile-only sanity check that the new voices build for the F765 target.
arm: | build
	@for v in $(VOICES) $(SUPPORT); do \
		echo "  arm-cc $$v"; \
		$(ARM_CC) $(ARM_CFLAGS) $(INCLUDES) -c $(SRC_DIR)/$$v.c -o build/$$v.arm.o || exit 1; \
	done
	@echo "ARM cross-compile OK"

clean:
	rm -rf build $(BIN) out/*.wav

.PHONY: all run compare arm clean
