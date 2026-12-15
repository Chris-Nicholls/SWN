/*
 * drum_voice.c - registry of all ported drum-voice algorithms
 *
 * -----------------------------------------------------------------------------
 */

#include <stddef.h>

#include "drum_voice.h"

/* The "Ride audition" page's opening knob positions, which is where the
 * voicing was judged: tone, decay, strike zone (just on the bell side of
 * the bow). */
static const DrumVoiceDefaults kRideDefaults = { .filter = 0.53f, .decay = 0.53f, .other = 0.45f };

/* Both halves of the shared hat (see drum_voice_hat.c): tone, ring time,
 * then closing time for the closed one and how far it opens for the open. */
static const DrumVoiceDefaults kHatClosedDefaults = { .filter = 0.55f, .decay = 0.50f, .other = 0.35f };
static const DrumVoiceDefaults kHatOpenDefaults   = { .filter = 0.50f, .decay = 0.45f, .other = 0.70f };

/* When DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER is defined (Makefile's
 * INCLUDE_MPUMP_CHIP_ROLLER_DRUMS=0), this drops the mpump/chip/roller
 * rows below entirely rather than nulling their `ops` in place, which
 * shifts every later voice's preset index -- see the Makefile comment.
 * TEMPORARY, local-size-testing use only. */
const DrumVoiceEntry kDrumVoiceRegistry[] = {
#ifndef DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER
	{ &drum_voice_mpump_kick,        "mpump kick",     DRUM_CAT_KICK,       DRUM_ENGINE_MPUMP,  3.244f },
	{ &drum_voice_mpump_snare,       "mpump snare",    DRUM_CAT_SNARE,      DRUM_ENGINE_MPUMP,  0.752f },
#endif
	{ &drum_voice_deluge_kick,       "deluge kick",    DRUM_CAT_KICK,       DRUM_ENGINE_DELUGE, 2.368f },
	{ &drum_voice_deluge_snare,      "deluge snare",   DRUM_CAT_SNARE,      DRUM_ENGINE_DELUGE, 1.455f },
	{ &drum_voice_deluge_closed_hat, "deluge chat",    DRUM_CAT_CLOSED_HAT, DRUM_ENGINE_DELUGE, 0.678f },
	{ &drum_voice_deluge_open_hat,   "deluge ohat",    DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_DELUGE, 2.512f },
	{ &drum_voice_deluge_cowbell,    "deluge cowbell", DRUM_CAT_OTHER,      DRUM_ENGINE_DELUGE, 0.596f },
#ifndef DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER
	{ &drum_voice_mpump_closed_hat,  "mpump chat",     DRUM_CAT_CLOSED_HAT, DRUM_ENGINE_MPUMP,  0.704f },
	{ &drum_voice_mpump_open_hat,    "mpump ohat",     DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_MPUMP,  0.540f },
	{ &drum_voice_mpump_crash,       "mpump crash",    DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_MPUMP,  0.696f },
	{ &drum_voice_mpump_ride,        "mpump ride",     DRUM_CAT_OTHER,      DRUM_ENGINE_MPUMP,  0.687f },
	{ &drum_voice_mpump_rimshot,     "mpump rim",      DRUM_CAT_OTHER,      DRUM_ENGINE_MPUMP,  1.147f },
	{ &drum_voice_mpump_tom,         "mpump tom",      DRUM_CAT_OTHER,      DRUM_ENGINE_MPUMP,  0.640f },
	{ &drum_voice_mpump_cowbell,     "mpump cowbell",  DRUM_CAT_OTHER,      DRUM_ENGINE_MPUMP,  1.169f },
	{ &drum_voice_mpump_clap,        "mpump clap",     DRUM_CAT_OTHER,      DRUM_ENGINE_MPUMP,  1.079f },
	{ &drum_voice_chip_kick,         "chip kick",      DRUM_CAT_KICK,       DRUM_ENGINE_CHIP,   0.796f },
	{ &drum_voice_chip_snare,        "chip snare",     DRUM_CAT_SNARE,      DRUM_ENGINE_CHIP,   0.398f },
	{ &drum_voice_chip_closed_hat,   "chip chat",      DRUM_CAT_CLOSED_HAT, DRUM_ENGINE_CHIP,   0.398f },
	{ &drum_voice_chip_open_hat,     "chip ohat",      DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_CHIP,   0.398f },
	{ &drum_voice_chip_perc,         "chip perc",      DRUM_CAT_OTHER,      DRUM_ENGINE_CHIP,   0.398f },
	{ &drum_voice_chip_cowbell,      "chip cowbell",   DRUM_CAT_OTHER,      DRUM_ENGINE_CHIP,   0.398f },
	{ &drum_voice_roller_kick,       "roller kick",    DRUM_CAT_KICK,       DRUM_ENGINE_ROLLER, 1.508f },
	{ &drum_voice_roller_snare,      "roller snare",   DRUM_CAT_SNARE,      DRUM_ENGINE_ROLLER, 1.491f },
	{ &drum_voice_roller_closed_hat, "roller chat",    DRUM_CAT_CLOSED_HAT, DRUM_ENGINE_ROLLER, 0.787f },
	{ &drum_voice_roller_open_hat,   "roller ohat",    DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_ROLLER, 1.000f },
	{ &drum_voice_roller_ride,       "roller ride",    DRUM_CAT_OTHER,      DRUM_ENGINE_ROLLER, 1.070f },
	{ &drum_voice_roller_crash,      "roller crash",   DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_ROLLER, 1.642f },
	{ &drum_voice_roller_perc,       "roller perc",    DRUM_CAT_OTHER,      DRUM_ENGINE_ROLLER, 0.680f },
	{ &drum_voice_roller_rimshot,    "roller rim",     DRUM_CAT_OTHER,      DRUM_ENGINE_ROLLER, 0.994f },
#endif /* DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER */
	{ &drum_voice_plaits_kick,       "plaits kick",    DRUM_CAT_KICK,       DRUM_ENGINE_PLAITS, 2.776f },
	{ &drum_voice_plaits_snare,      "plaits snare",   DRUM_CAT_SNARE,      DRUM_ENGINE_PLAITS, 1.594f },
	/* Same voice under both hat categories: on the 808 circuit closed
	 * and open hats are one generator at two decay settings, so it is
	 * worth reaching from either channel's shape cycle. Their measured
	 * loudness only differs ~0.1dB (open vs closed decay), so both rows
	 * share one trim rather than encoding a difference too small to
	 * matter -- and drum_voice_mix_trim() always resolves this shared
	 * ops pointer to whichever row is listed first anyway. */
	{ &drum_voice_plaits_hihat,      "plaits chat",    DRUM_CAT_CLOSED_HAT, DRUM_ENGINE_PLAITS, 1.743f },
	{ &drum_voice_plaits_hihat,      "plaits ohat",    DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_PLAITS, 1.743f },
	{ &drum_voice_phisem_shaker,     "phisem shaker",  DRUM_CAT_OTHER,      DRUM_ENGINE_PHISEM, 1.714f },
	{ &drum_voice_capture_crash,       "capture crash",       DRUM_CAT_OPEN_HAT, DRUM_ENGINE_CAPTURE, 1.256f },
	{ &drum_voice_capture_crash_shiny, "capture crash shiny", DRUM_CAT_OPEN_HAT, DRUM_ENGINE_CAPTURE, 2.512f },
	{ &drum_voice_capture_kick_beef,   "capture kick beef",   DRUM_CAT_KICK,     DRUM_ENGINE_CAPTURE, 5.024f },
	{ &drum_voice_capture_kick_live,   "capture kick live",   DRUM_CAT_KICK,     DRUM_ENGINE_CAPTURE, 5.024f },
	{ &drum_voice_capture_snare_real,  "capture snare real",  DRUM_CAT_SNARE,    DRUM_ENGINE_CAPTURE, 0.710f },
	{ &drum_voice_capture_snare_roomy, "capture snare roomy", DRUM_CAT_SNARE,    DRUM_ENGINE_CAPTURE, 0.777f },
	{ &drum_voice_fm_ring,             "fm ring",             DRUM_CAT_OTHER,    DRUM_ENGINE_FM,      0.538f },
	/* Trim set from a running pattern, level with fm ring and the shaker
	 * (the other default "Other" voices). The survey's single-hit average
	 * reads this one ~10dB too quiet because of its long, low ring. */
	{ &drum_voice_ride,                "ride",                DRUM_CAT_OTHER,    DRUM_ENGINE_RIDE,    3.500f, &kRideDefaults },
	/* Keep these two trims equal: a ringing open sound moves from one
	 * channel to the other as it closes, so a difference would be heard as
	 * a jump. Balance them inside the voice (kHatEnd) instead. */
	{ &drum_voice_hat_closed,          "morph chat",          DRUM_CAT_CLOSED_HAT, DRUM_ENGINE_HAT,   1.200f, &kHatClosedDefaults },
	{ &drum_voice_hat_open,            "morph ohat",          DRUM_CAT_OPEN_HAT,   DRUM_ENGINE_HAT,   1.200f, &kHatOpenDefaults },
};

const uint8_t kNumDrumVoices = sizeof(kDrumVoiceRegistry) / sizeof(kDrumVoiceRegistry[0]);

int8_t drum_voice_registry_index(const DrumVoiceOps *ops)
{
	if (!ops)
		return -1;

	for (uint8_t i = 0; i < kNumDrumVoices; i++)
		if (kDrumVoiceRegistry[i].ops == ops)
			return (int8_t)i;

	return -1;
}

const DrumVoiceOps *drum_voice_registry_lookup(uint8_t index)
{
	if (index >= kNumDrumVoices)
		return NULL;

	return kDrumVoiceRegistry[index].ops;
}

DrumVoiceEngine drum_voice_engine_of(const DrumVoiceOps *ops)
{
	int8_t idx = drum_voice_registry_index(ops);
	return (idx >= 0) ? kDrumVoiceRegistry[idx].engine : DRUM_ENGINE_MPUMP;
}

const DrumVoiceDefaults *drum_voice_defaults_of(const DrumVoiceOps *ops)
{
	int8_t idx = drum_voice_registry_index(ops);
	return (idx >= 0) ? kDrumVoiceRegistry[idx].defaults : NULL;
}

float drum_voice_mix_trim(const DrumVoiceOps *ops)
{
	int8_t idx = drum_voice_registry_index(ops);
	return (idx >= 0) ? kDrumVoiceRegistry[idx].mix_trim : 1.0f;
}
