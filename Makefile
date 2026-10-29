# Makefile by Dan Green <danngreen1@gmail.com>
#

BINARYNAME 		= main

COMBO 			= build/combo
BOOTLOADER_DIR 	= bootloader
BOOTLOADER_HEX 	= bootloader/build/bootloader.hex

FIRMWARE_RELEASE_DIR = LOCAL/Firmwares
FIRMWARE_RELEASE_NAME = SWN_firmware


STARTUP 		= startup_stm32f765xx.s
SYSTEM 			= system_stm32f7xx.c
LOADFILE 		= STM32F765ZGTx_FLASH.ld

DEVICE 			= stm32/device
CORE 			= stm32/core
PERIPH 			= stm32/periph

BUILDDIR 		= build

SOURCES  += $(wildcard $(PERIPH)/src/*.c)
SOURCES  += $(DEVICE)/src/$(STARTUP)
SOURCES  += $(DEVICE)/src/$(SYSTEM)
SOURCES  += $(wildcard src/*.c)
SOURCES  += $(wildcard src/*.cc)
SOURCES  += $(wildcard src/*.cpp)
SOURCES  += $(wildcard src/drivers/*.c)

# Set INCLUDE_MPUMP_CHIP_ROLLER_DRUMS=0 to drop the mpump/chip/roller
# drum-voice families from the build to cut binary size. Defaulted to 0
# FOR NOW while those families are unused (they're also hidden from
# voice selection at runtime -- see voice_engine_hidden() in drum_ui.c --
# so this is a belt-and-braces size cut on top of that, not the only
# thing keeping them out of reach). kDrumVoiceRegistry's rows for these
# families are dropped entirely rather than nulled in place (see the
# DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER guards in
# drum_voice.h/drum_voice.c/drum_ui.c), which shifts every later voice's
# preset index -- do not flash a build with this =0 and then load/save
# presets you care about; set INCLUDE_MPUMP_CHIP_ROLLER_DRUMS=1 first.
INCLUDE_MPUMP_CHIP_ROLLER_DRUMS ?= 0
ifeq ($(INCLUDE_MPUMP_CHIP_ROLLER_DRUMS),0)
SOURCES := $(filter-out src/drum_voice_mpump_%.c src/drum_voice_chip_%.c src/drum_voice_roller_%.c src/drum_roller_metal.c,$(SOURCES))
DRUM_VOICE_CFLAGS += -DDRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER
endif

SOURCES  += $(wildcard $(CORE)/src/*.c)
SOURCES  += $(wildcard $(CORE)/src/*.s)

# Plaits & Stmlib
# Note: Excluding plaits/plaits.cc (main) and stmlib/system (hardware specific)

# Set INCLUDE_PLAITS_ENGINES=0 to exclude Plaits synthesis engines from the binary.
# The LPG (low-pass gate) is always included. Browsing Plaits "spheres" still works
# but rendering will output silence.
INCLUDE_PLAITS_ENGINES ?= 0

ifeq ($(INCLUDE_PLAITS_ENGINES),1)
SOURCES  += $(wildcard src/plaits/dsp/*.cc)
SOURCES  += $(wildcard src/plaits/dsp/*/*.cc)
SOURCES  += src/plaits/resources.cc
ARCH_CFLAGS += -DINCLUDE_PLAITS_ENGINES
endif

# Plaits' purpose-built drum engines are always built: they back the
# drum_voice_plaits_* voices in the drum-station registry, and are tiny
# compared to the full INCLUDE_PLAITS_ENGINES melodic set above.
# (The hi-hat is a header-only template, driven directly by
# src/drum_voice_plaits_hihat.cpp -- no hi_hat_engine.cc needed.)
# resources.cc is pulled in for lut_sine, which the drum models' sine
# oscillator indexes; --gc-sections drops the rest of its tables.
SOURCES  += src/plaits/dsp/engine/bass_drum_engine.cc
SOURCES  += src/plaits/dsp/engine/snare_drum_engine.cc
SOURCES  += src/plaits/resources.cc

# stmlib is always needed (LPG uses stmlib DSP utilities)
SOURCES  += $(wildcard src/stmlib/dsp/*.cc)
SOURCES  += $(wildcard src/stmlib/utils/*.cc)

# CMSIS-DSP
CMSIS_DSP_DIR = src/stmlib/third_party/STM/CMSIS/DSP_Lib
SOURCES += $(CMSIS_DSP_DIR)/BasicMathFunctions/arm_add_f32.c \
           $(CMSIS_DSP_DIR)/BasicMathFunctions/arm_mult_f32.c \
           $(CMSIS_DSP_DIR)/BasicMathFunctions/arm_scale_f32.c \
           $(CMSIS_DSP_DIR)/FilteringFunctions/arm_biquad_cascade_df1_f32.c

OBJECTS   = $(addprefix $(BUILDDIR)/, $(addsuffix .o, $(sort $(basename $(SOURCES)))))

DEPS = $(OBJECTS:.o=.d)

INCLUDES += -I$(DEVICE)/include \
			-I$(CORE)/include \
			-I$(PERIPH)/include \
			-I inc \
			-I inc/drivers \
			-I inc/tests \
			-I src \
			-I src/stmlib/third_party/STM/CMSIS/CM3_h7xx

ELF 	= $(BUILDDIR)/$(BINARYNAME).elf
HEX 	= $(BUILDDIR)/$(BINARYNAME).hex
BIN 	= $(BUILDDIR)/$(BINARYNAME).bin

ARCH 	= arm-none-eabi
CC 		= $(ARCH)-gcc
CXX		= $(ARCH)-g++
LD 		= $(ARCH)-g++
AS 		= $(ARCH)-as
OBJCPY 	= $(ARCH)-objcopy
OBJDMP 	= $(ARCH)-objdump
GDB 	= $(ARCH)-gdb
SZ 		= $(ARCH)-size

SZOPTS 	= -d

CPU = -mcpu=cortex-m7 
FPU = -mfpu=fpv5-d16
FLOAT-ABI = -mfloat-abi=hard 
MCU = $(CPU) -mthumb -mlittle-endian $(FPU) $(FLOAT-ABI)
TUNE_FLAGS = -mtune=cortex-m7 -mno-unaligned-access
ADVANCED_OPTIMIZATIONS = -fno-math-errno -fno-trapping-math -fno-signed-zeros -fassociative-math -fmerge-all-constants

ARCH_CFLAGS = 	-DARM_MATH_CM7 \
				-D'__FPU_PRESENT=1' \
				-DUSE_HAL_DRIVER \
				-DSTM32F765xx

# Default optimization for release (Speed)
OPTFLAG ?= -Ofast -flto -fuse-linker-plugin -fwhole-program 
DEBUG_FLAG ?= -g3

CFLAGS = $(DEBUG_FLAG) -Wall \
	-fsingle-precision-constant \
	$(ARCH_CFLAGS) $(MCU) $(TUNE_FLAGS) $(ADVANCED_OPTIMIZATIONS) \
	-I. $(INCLUDES) \
	-fno-common \
	-fdata-sections -ffunction-sections \
	-specs=nano.specs \
	$(DRUM_VOICE_CFLAGS) \

DEPFLAGS = -MMD -MP -MF $(BUILDDIR)/$(basename $<).d



CXXFLAGS=$(CFLAGS) \
	-D_USE_MATH_DEFINES \
	-DM_PI=3.14159265358979323846 \
	-std=c++14 \
	-fno-rtti \
	-fno-exceptions \
	-Werror=return-type \
	-Wdouble-promotion \
	-Wno-register \

AFLAGS = $(MCU) 

LDSCRIPT = $(DEVICE)/$(LOADFILE)

LFLAGS =  -Wl,-Map,build/main.map,--cref \
	-Wl,--gc-sections \
	-flto=8 \
	$(MCU) \
	-specs=nano.specs \
	-T $(LDSCRIPT)

# build/src/hardware_tests.o: OPTFLAG = -O0

# Tried an -Os override here (isolated from the -flto -fwhole-program
# partition, same pattern as led_cont.o's -O0 below): made the binary
# LARGER (+6.2KB), not smaller. Pulling a file out of the whole-program
# LTO partition loses the cross-TU inlining/dead-code-elimination that
# partition was already doing, and that costs more than -Os saves locally.
# See the Makefile-wide OPTFLAG default instead if pursuing -Os further.

#-----------------------------------
# Uncomment to compile unoptimized:

# # Main:
# # -----
# build/src/main.o: OPTFLAG = -O0
#
# # LFOS
# # -------
# build/src/params_lfo.o: OPTFLAG = -O0
# build/src/params_lfo_clk.o: OPTFLAG = -O0
# build/src/params_lfo_period.o: OPTFLAG = -O0

# # Audio
# # ------
# build/src/oscillator.o: OPTFLAG = -O0
# build/src/audio_util.o: OPTFLAG = -O0
# build/src/wavetable_editing.o: OPTFLAG = -O0
# build/src/wavetable_saveload.o: OPTFLAG = -O0
# build/src/wavetable_recording.o: OPTFLAG = -O0
# build/src/wavetable_effects.o: OPTFLAG = -O0
# build/src/resample.o: OPTFLAG = -O0
# build/src/fft_filter.o: OPTFLAG = -O0


# # Parameters
# # ----------
# build/src/params_update.o: OPTFLAG = -O0
# build/src/params_wt_browse.o: OPTFLAG = -O0

# build/src/analog_conditioning.o: OPTFLAG = -O0
# build/src/UI_conditioning.o: OPTFLAG = -O0
# build/src/quantz_scales.o: OPTFLAG = -O0

# Not a performance concern (LED-ring refresh only needs to keep up with a
# 60Hz redraw), and needed as a workaround: -Ofast -flto -fwhole-program
# together miscompile display_drum_param() in a way that hard-faults on
# boot -- confirmed by bisecting the drum-station's chaos/ghost/randomization
# feature work down to this file specifically (every other file at full
# -Ofast, this one alone dropped to -O0 fixes it outright), and ruled out
# jump-table codegen as the specific mechanism (rewriting the switch as an
# equivalent if-else chain made no difference). Root GCC-internals cause
# not identified; this is the same escape hatch a previous run into this
# already apparently used, going by the line having existed here already.
build/src/led_cont.o: OPTFLAG = -O0
# build/src/ui_modes.o: OPTFLAG = -O0


# Timers
# build/src/timekeeper.o: OPTFLAG = -O0

# # Special Modes
# # -------------
# build/src/calibration.o: OPTFLAG = -O0
# build/src/system_mode.o: OPTFLAG = -O0
# build/src/led_color_adjust.o: OPTFLAG = -O0
#
# build/src/preset_manager.o: OPTFLAG = -O0
# build/src/preset_manager_UI.o: OPTFLAG = -O0
# build/src/preset_manager_undo.o: OPTFLAG = -O0
#



# # Drivers:
# # --------
#
# ADC
# build/src/drivers/adc_builtin_driver.o: OPTFLAG = -O0
# build/src/drivers/ads8634_driver.o: OPTFLAG = -O0
# build/src/adc_interface.o: OPTFLAG = -O0
# build/src/analog_conditioning.o: OPTFLAG = -O0
#
# GPIO Setup
# build/src/gpio_pins.o: OPTFLAG = -O0
# build/src/hardware_controls.o: OPTFLAG = -O0
#
# GPIO Controls
# build/src/drivers/button_driver.o: OPTFLAG = -O0
# build/src/drivers/mono_led_driver.o: OPTFLAG = -O0
# build/src/drivers/rotary_driver.o: OPTFLAG = -O0
# build/src/drivers/switch_driver.o: OPTFLAG = -O0
#
# PWM LEDs
# build/src/drivers/pca9685_driver.o: OPTFLAG = -O0
# build/stm32/periph/src/stm32f7xx_hal_i2c.o: OPTFLAG = -O0
# build/src/drivers/leds_pwm.o: OPTFLAG = -O0
#
# PWM Timer outputs
# build/src/envout_pwm.o: OPTFLAG = -O0
#
# External Flash
# build/src/drivers/flash_S25FL127.o: OPTFLAG = -O0
# build/src/drivers/flashram_spidma.o: OPTFLAG = -O0
# build/src/sphere_flash_io.o: OPTFLAG = -O0
# build/src/wavetable_play_export.o: OPTFLAG = -O0

# Sel Bus
# build/src/drivers/uart_driver.o: OPTFLAG = -O0
# build/src/sel_bus.o: OPTFLAG = -O0
# build/stm32/periph/src/stm32f7xx_hal_uart.o: OPTFLAG = -O0
#-----------------------------------


all: Makefile $(BIN) $(HEX)

combo: $(COMBO).hex 
$(COMBO).hex:  $(BOOTLOADER_HEX) $(BIN) $(HEX)
	cat  $(HEX) $(BOOTLOADER_HEX) | \
	awk -f $(BOOTLOADER_DIR)/util/merge_hex.awk > $(COMBO).hex
	$(OBJCPY) -I ihex -O binary $(COMBO).hex $(COMBO).bin


$(BIN): $(ELF)
	$(OBJCPY) -O binary $< $@
	$(OBJDMP) -x --syms $< > $(addsuffix .dmp, $(basename $<))
	ls -l $@ $<

$(HEX): $(ELF)
	$(OBJCPY) --output-target=ihex $< $@
	$(SZ) $(SZOPTS) $(ELF)

$(ELF): $(OBJECTS) 
	@echo "Linking..."
	@$(LD) $(LFLAGS) -o $@ $(OBJECTS)

$(BUILDDIR)/%.o: %.c $(BUILDDIR)/%.d
	@mkdir -p $(dir $@)
	@echo "Compiling $< at $(OPTFLAG)"
	@$(CC) -c $(DEPFLAGS) $(OPTFLAG) $(CFLAGS) $< -o $@

$(BUILDDIR)/%.o: %.cpp $(BUILDDIR)/%.d
	@mkdir -p $(dir $@)
	@echo "Compiling $< at $(OPTFLAG)"
	@$(CXX) -c $(DEPFLAGS) $(OPTFLAG) $(CXXFLAGS) $< -o $@

$(BUILDDIR)/%.o: %.cc $(BUILDDIR)/%.d
	@mkdir -p $(dir $@)
	@echo "Compiling $< at $(OPTFLAG)"
	@$(CXX) -c $(DEPFLAGS) $(OPTFLAG) $(CXXFLAGS) $< -o $@

$(BUILDDIR)/%.o: %.s
	mkdir -p $(dir $@)
	$(AS) $(AFLAGS) $< -o $@ > $(addprefix $(BUILDDIR)/, $(addsuffix .lst, $(basename $<)))

flash: $(BIN)
	st-flash write $(BIN) 0x08010000

clean:
	rm -rf $(BUILDDIR)

%.d: ;

ifneq "$(MAKECMDGOALS)" "clean"
-include $(DEPS)
endif

wav: fsk-wav

fsk-wav: $(BIN)
	# -k is the blank after a PLAIN page (no flash erase -- just a 16KB
	# word-program, fast); -e is the blank after a page that lands on a
	# real flash sector-erase boundary (see SWN_FLASH_SECTOR_ADDRESSES in
	# encoder.py), which needs the full margin -k used to give every page
	# unconditionally. Only ~4-6 of a typical build's ~20 pages are real
	# boundaries, so this cuts the total blank time substantially without
	# touching the erase-boundary margin at all.
	export PYTHONPATH='.' && python3 stm_audio_bootloader/fsk/encoder.py \
		-s 44100 -b 16 -n 8 -z 4 -p 256 -g 16384 -k 300 -e 1800 \
		$(BIN)

release: wav
	@read -p "Version (example: v2.0): " RELEASEVERSION && \
	mv "$(BUILDDIR)/$(BINARYNAME).wav" "$(FIRMWARE_RELEASE_DIR)/$(FIRMWARE_RELEASE_NAME)_$$RELEASEVERSION.wav" && \
	zip -j "$(FIRMWARE_RELEASE_DIR)/$(FIRMWARE_RELEASE_NAME)_$$RELEASEVERSION.zip" "$(FIRMWARE_RELEASE_DIR)/$(FIRMWARE_RELEASE_NAME)_$$RELEASEVERSION.wav"

.PHONY: dev
dev: OPTFLAG = -Os -flto
dev: DEBUG_FLAG = -g1
dev: all

# Size-optimised build + wav for audio flashing (~124KB instead of ~227KB)
.PHONY: small small-wav
small: OPTFLAG = -Os -flto -fuse-linker-plugin -fwhole-program
small: all

small-wav: OPTFLAG = -Os -flto -fuse-linker-plugin -fwhole-program
small-wav: wav
