# Offline perceptual-loudness survey across the ENTIRE drum-voice registry
# (kDrumVoiceRegistry in src/drum_voice.c) -- every family, including
# mpump/chip/roller even though those are currently hidden from selection
# in the firmware build (DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER). Renders
# each voice at a fixed neutral setting, applies the ITU-R BS.1770 K-
# weighting filter (the standard loudness-metering pre-filter: it rolls
# off bass and adds a shelf boost around 2-4kHz, which is exactly the
# "kick reads quiet / ride reads loud at equal sample amplitude" effect
# this survey exists to correct for), and reports each voice's K-weighted
# level next to its raw peak. See gain_table.py for turning that into
# per-voice mix_trim corrections.
#
# Usage:
#   make run      # build + render every voice, print the loudness table
#   make clean

CC      ?= clang
CXX     ?= clang++
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu11
CXXFLAGS?= -O2 -g -Wall -Wextra -std=c++14 -fno-exceptions -fno-rtti
# -DTEST swaps stmlib's Cortex-M inline asm for portable C (see the plaits
# harness's Makefile). Deliberately NOT defining
# DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER here -- this survey wants every
# registered voice, not just what's currently selectable on hardware.
INCLUDES = -I ../../inc -I ../../src -DTEST

SRC_DIR = ../../src

VOICES_C = drum_voice_mpump_kick drum_voice_mpump_snare \
           drum_voice_mpump_closed_hat drum_voice_mpump_open_hat \
           drum_voice_mpump_crash drum_voice_mpump_ride \
           drum_voice_mpump_rimshot drum_voice_mpump_tom \
           drum_voice_mpump_cowbell drum_voice_mpump_clap \
           drum_voice_deluge_kick drum_voice_deluge_snare \
           drum_voice_deluge_closed_hat drum_voice_deluge_open_hat \
           drum_voice_deluge_cowbell \
           drum_voice_chip_kick drum_voice_chip_snare \
           drum_voice_chip_closed_hat drum_voice_chip_open_hat \
           drum_voice_chip_perc drum_voice_chip_cowbell \
           drum_voice_roller_kick drum_voice_roller_snare \
           drum_voice_roller_closed_hat drum_voice_roller_open_hat \
           drum_voice_roller_ride drum_voice_roller_crash \
           drum_voice_roller_perc drum_voice_roller_rimshot \
           drum_voice_phisem_shaker drum_voice_fm_ring drum_voice_ride drum_voice_hat \
           drum_voice_capture_crash drum_voice_capture_crash_shiny \
           drum_voice_capture_kick_beef drum_voice_capture_kick_live \
           drum_voice_capture_snare_real drum_voice_capture_snare_roomy

VOICES_CPP = drum_voice_plaits_kick drum_voice_plaits_snare drum_voice_plaits_hihat

SUPPORT_C = drum_voice drum_shared_filter drum_roller_metal drum_capture_dsp

VENDOR_CPP = plaits/dsp/engine/bass_drum_engine \
             plaits/dsp/engine/snare_drum_engine \
             plaits/resources \
             stmlib/dsp/units \
             stmlib/utils/random

OBJS = $(addprefix build/,$(addsuffix .o,$(VOICES_C) $(SUPPORT_C))) \
       $(addprefix build/,$(addsuffix .o,$(VOICES_CPP) $(VENDOR_CPP))) \
       build/test_main.o

BIN = loudness_survey

all: $(BIN)

dirs:
	mkdir -p build out build/plaits/dsp/engine build/plaits build/stmlib/dsp build/stmlib/utils

$(BIN): $(OBJS)
	$(CXX) $(OBJS) -o $@ -lm

build/%.o: $(SRC_DIR)/%.c | dirs
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

build/%.o: $(SRC_DIR)/%.cpp | dirs
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

build/%.o: $(SRC_DIR)/%.cc | dirs
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

build/test_main.o: test_main.cpp wav_io.hpp | dirs
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@

run: $(BIN)
	./$(BIN) out

clean:
	rm -rf build $(BIN) out

.PHONY: all dirs run clean
