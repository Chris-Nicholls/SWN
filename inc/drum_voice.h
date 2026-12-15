/*
 * drum_voice.h
 *
 * Uniform vtable interface for drum-voice DSP algorithms (see the
 * "New drum-voice abstraction" section of the drum-station plan).
 * Pure standard C, no STM32/HAL dependency, so voice algorithms can
 * be built and tested on a host machine before hardware wiring.
 *
 * -----------------------------------------------------------------------------
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

/* Every ported family renders at this rate; the mpump port derives
 * all its exp()/sin() time constants from it directly. */
#define DRUM_VOICE_SAMPLE_RATE 48000.0f

/* Per-channel voice state budgets. Most channels get the small one; the
 * two "Other" channels (E, F) get the large one, which is what lets them
 * hold the ride's delay lines -- giving it to all six would nearly fill
 * DTCM. drum_ui_bind_voice() refuses any voice bigger than its channel's
 * budget (see drum_chan_state_bytes()). */
#define DRUM_VOICE_STATE_BYTES			768
#define DRUM_VOICE_STATE_BYTES_LARGE	10752

typedef struct DrumVoiceOps {
	void (*init)(void *state);                           /* sets sane defaults on freshly allocated (state_size)-byte storage; call once before any other op */
	void (*trigger)(void *state, float pitch);          /* pitch: semitone offset from the voice's nominal tuning */
	void (*render)(void *state, float *out, int n);      /* fills out[0..n) with mono samples, accumulates internal time */
	void (*set_filter)(void *state, float cutoff01);     /* forwards into the voice's shared post-filter, see drum_shared_filter.h */
	void (*set_decay)(void *state, float decay01);       /* 0..1 -> voice-specific decay/release mapping */
	void (*set_other)(void *state, float other01);       /* 0..1 -> voice-specific character knob, see per-voice .c comment */
	size_t state_size;                                   /* bytes to allocate for the opaque state passed to the above */
	/* Optional, and LAST in the struct on purpose: the plaits voices are
	 * C++ and initialise this table positionally, so a field inserted
	 * above would silently shift their function pointers. Left unset it
	 * is NULL, which means "no stereo image of its own" -- the mix stage
	 * then uses render() with the usual channel-parity pan. A voice fills
	 * this in only when it can produce genuinely different L/R content
	 * without synthesising twice; the FM ring pans its six operators,
	 * costing six multiply-adds and staying exactly mono-safe. */
	void (*render_stereo)(void *state, float *outL, float *outR, int n);
	/* Optional, and after render_stereo for the same reason it is last.
	 * Called just before trigger() with the new hit's gain (the channel's
	 * accent_gain: ghost ~0.12, unaccented 0.6, accent 1.0). A voice that
	 * fills this in owns its dynamics, and the mix stage stops scaling its
	 * output by accent_gain -- for a voice that rings on through later
	 * hits, that scaling would make a ghost note duck the previous hit's
	 * tail. */
	void (*set_velocity)(void *state, float vel);
	/* Optional, for open-hat voices; last, as above. Called when the
	 * closed-hat channel fires, in place of the usual choke (a hard
	 * init()): the voice closes itself from wherever it is. */
	void (*close)(void *state);
} DrumVoiceOps;

/* mpump/chip/roller families are compiled out when
 * DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER is defined (see Makefile's
 * INCLUDE_MPUMP_CHIP_ROLLER_DRUMS=0 -- a TEMPORARY, local-size-testing
 * knob, not for a build you'll load saved presets into: their
 * kDrumVoiceRegistry rows are dropped too, in drum_voice.c, which shifts
 * every later voice's preset index). */
#ifndef DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER

/* mpump-style family. */
extern const DrumVoiceOps drum_voice_mpump_kick;
extern const DrumVoiceOps drum_voice_mpump_snare;
extern const DrumVoiceOps drum_voice_mpump_closed_hat;
extern const DrumVoiceOps drum_voice_mpump_open_hat;
extern const DrumVoiceOps drum_voice_mpump_crash;
extern const DrumVoiceOps drum_voice_mpump_ride;
extern const DrumVoiceOps drum_voice_mpump_rimshot;
extern const DrumVoiceOps drum_voice_mpump_tom;
extern const DrumVoiceOps drum_voice_mpump_cowbell;
extern const DrumVoiceOps drum_voice_mpump_clap;

#endif /* DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER */

/* Deluge-style family (Phase 2: kick, snare, closed/open hat, cowbell; cymbal TODO). */
extern const DrumVoiceOps drum_voice_deluge_kick;
extern const DrumVoiceOps drum_voice_deluge_snare;
extern const DrumVoiceOps drum_voice_deluge_closed_hat;
extern const DrumVoiceOps drum_voice_deluge_open_hat;
extern const DrumVoiceOps drum_voice_deluge_cowbell;

#ifndef DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER

/* Chiptune (NES APU) family. */
extern const DrumVoiceOps drum_voice_chip_kick;
extern const DrumVoiceOps drum_voice_chip_snare;
extern const DrumVoiceOps drum_voice_chip_closed_hat;
extern const DrumVoiceOps drum_voice_chip_open_hat;
extern const DrumVoiceOps drum_voice_chip_perc;
extern const DrumVoiceOps drum_voice_chip_cowbell;

/* ROLLER-style family. */
extern const DrumVoiceOps drum_voice_roller_kick;
extern const DrumVoiceOps drum_voice_roller_snare;
extern const DrumVoiceOps drum_voice_roller_closed_hat;
extern const DrumVoiceOps drum_voice_roller_open_hat;
extern const DrumVoiceOps drum_voice_roller_ride;
extern const DrumVoiceOps drum_voice_roller_crash;
extern const DrumVoiceOps drum_voice_roller_perc;
extern const DrumVoiceOps drum_voice_roller_rimshot;

#endif /* DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER */

/* Plaits (Mutable Instruments) drum engines. */
extern const DrumVoiceOps drum_voice_plaits_kick;
extern const DrumVoiceOps drum_voice_plaits_snare;
extern const DrumVoiceOps drum_voice_plaits_hihat;

/* PhISEM-style stochastic particle voices (Perry Cook). */
extern const DrumVoiceOps drum_voice_phisem_shaker;

/* Six FM operators in a feedback ring -- inharmonic density from six
 * oscillators and no delay memory, the only cymbal experiment here that
 * fits the per-voice state budget. Stereo via per-operator panning. */
extern const DrumVoiceOps drum_voice_fm_ring;

/* Noise burst into a feedback delay network, matched to recordings of a
 * real ride. Needs a DRUM_VOICE_STATE_BYTES_LARGE channel. */
extern const DrumVoiceOps drum_voice_ride;

/* One hi-hat body played from both hat channels: closed hits morph the
 * ringing open sound into the closed one instead of cutting it. Each
 * belongs on its own channel only -- they share a single static body. */
extern const DrumVoiceOps drum_voice_hat_closed;
extern const DrumVoiceOps drum_voice_hat_open;

/* Captured-wavetable family: built from real acoustic recordings sliced
 * into 512-sample tables (see drum_capture_dsp.h and
 * drum_prototype/render_wavetable_drums.py), unlike every other family
 * above which is fully procedural. */
extern const DrumVoiceOps drum_voice_capture_crash;
extern const DrumVoiceOps drum_voice_capture_crash_shiny;
extern const DrumVoiceOps drum_voice_capture_kick_beef;
extern const DrumVoiceOps drum_voice_capture_kick_live;
extern const DrumVoiceOps drum_voice_capture_snare_real;
extern const DrumVoiceOps drum_voice_capture_snare_roomy;

/* Fixed per-channel roles -- see kChannelCategory in drum_ui.c for the
 * channel -> category mapping (channels E and F both map to
 * DRUM_CAT_OTHER, so it's an explicit table, not a 1:1 cast). LFO shape
 * cycles a channel through only its own category's voices, so it
 * always stays "a kick" (etc.) no matter how far you turn it.
 * DRUM_CAT_OTHER is the catch-all for anything that isn't one of the
 * other four (rimshot, tom, cowbell, clap, ride, perc, crash). Crash
 * voices are tagged DRUM_CAT_OPEN_HAT, not a category of their own --
 * they read as more hat-like than a distinct instrument. */
typedef enum DrumVoiceCategory {
	DRUM_CAT_KICK,
	DRUM_CAT_SNARE,
	DRUM_CAT_CLOSED_HAT,
	DRUM_CAT_OPEN_HAT,
	DRUM_CAT_OTHER,
	NUM_DRUM_CATEGORIES,
} DrumVoiceCategory;

/* Which ported DSP family a voice belongs to -- the "sound engine" the
 * LFOMODE button cycles a channel's voice within (see
 * read_voice_select_button() in drum_ui.c) and the LED ring colors by
 * (see display_drum_voice() in led_cont.c). Pure metadata like
 * `category` below, safe to edit freely. */
typedef enum DrumVoiceEngine {
	DRUM_ENGINE_MPUMP,
	DRUM_ENGINE_DELUGE,
	DRUM_ENGINE_CHIP,
	DRUM_ENGINE_ROLLER,
	DRUM_ENGINE_PLAITS,
	DRUM_ENGINE_PHISEM,
	DRUM_ENGINE_CAPTURE,
	DRUM_ENGINE_FM,
	DRUM_ENGINE_RIDE,
	DRUM_ENGINE_HAT,
	NUM_DRUM_ENGINES,
} DrumVoiceEngine;

/* All voices, in a fixed, append-only order -- this is what a saved
 * preset's per-channel voice byte indexes, so it survives a rebuild
 * (a raw DrumVoiceOps* would not: it's relink-dependent). Add new
 * voices only at the end; never reorder or remove an entry, or old
 * presets will silently load the wrong sound. `category`/`engine` are
 * pure metadata (not part of the index), safe to edit freely. */
/* mix_trim: linear gain applied at mixdown (see drum_voice_mix_trim()
 * below) to correct for perceptual loudness, not sample amplitude --
 * every voice here is already individually trimmed against clipping,
 * but a kick's ~60Hz fundamental reads far quieter than a cymbal's
 * 2-4kHz shimmer at the *same* sample amplitude (equal-loudness
 * contours), so left at 1.0 across the board the kit reads wildly
 * uneven no matter how carefully each voice avoids clipping on its
 * own. Derived offline in drum_prototype/loudness_survey (ITU-R
 * BS.1770 K-weighted loudness per voice, normalised to the registry's
 * median, clamped to +-8dB) -- rerun that survey and repaste this
 * column if a voice's DSP changes enough to shift its own loudness.
 * Exception: every KICK row carries an extra x2 on top of the surveyed
 * value, and "capture crash" and "fm ring" an extra x0.5 (by ear --
 * they read too quiet/loud in the kit), so reapply those when
 * repasting. */
/* Knob positions a voice was voiced at, for voices where they matter.
 * Loaded into the channel when the voice is picked with the LFOMODE button
 * (see read_voice_select_button() in drum_ui.c), never on a preset load. */
typedef struct DrumVoiceDefaults {
	float filter, decay, other;
} DrumVoiceDefaults;

typedef struct DrumVoiceEntry {
	const DrumVoiceOps *ops;
	const char *name;
	DrumVoiceCategory category;
	DrumVoiceEngine engine;
	float mix_trim;
	const DrumVoiceDefaults *defaults;	/* NULL: picking the voice leaves the knobs alone */
} DrumVoiceEntry;

extern const DrumVoiceEntry kDrumVoiceRegistry[];
extern const uint8_t kNumDrumVoices;

/* 1.0 if ops is NULL or not found -- a no-op trim is a harmless
 * fallback, same spirit as drum_voice_engine_of()'s DRUM_ENGINE_MPUMP.
 * Voices reused across two registry rows (plaits hihat under both chat
 * and ohat) resolve to whichever row's ops pointer is listed first;
 * both rows carry the same trim so it doesn't matter which. */
float drum_voice_mix_trim(const DrumVoiceOps *ops);

/* NULL if the voice has none (or ops is NULL/not found). */
const DrumVoiceDefaults *drum_voice_defaults_of(const DrumVoiceOps *ops);

/* -1 if ops is NULL or not found in the registry (shouldn't happen for
 * any ops actually in use, but callers serializing a preset should
 * treat -1 the same as "silent channel" rather than faulting). */
int8_t drum_voice_registry_index(const DrumVoiceOps *ops);

/* NULL if index is out of range (e.g. a preset saved by a future
 * firmware with more voices, loaded on an older build). */
const DrumVoiceOps *drum_voice_registry_lookup(uint8_t index);

/* DRUM_ENGINE_MPUMP (the first family) if ops is NULL or not found --
 * a harmless fallback color rather than a fault, same spirit as
 * drum_voice_registry_index()'s -1. */
DrumVoiceEngine drum_voice_engine_of(const DrumVoiceOps *ops);
