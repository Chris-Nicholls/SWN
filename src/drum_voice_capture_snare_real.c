/*
 * drum_voice_capture_snare_real.c
 *
 * Port of capture_snare_real() from
 * drum_prototype/render_wavetable_drums.py: a continuous morph across
 * OS_SC_Snare_Real.wav sliced into 10 captured 512-sample tables, played
 * back untransposed (freq = source_sr/table_len, see drum_capture_dsp.h),
 * under one overall exponential decay envelope. No tail synthesis -- this
 * whole voice is the captured-table playback layer.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_capture_data/capture_snare_real.h"
#include "drum_capture_dsp.h"
#include "drum_voice.h"
#include "drum_shared_filter.h"

/* source_sr/table_len -- render-engine-rate-independent, see
 * drum_capture_dsp.h's header comment. */
#define SNARE_REAL_NATURAL_FREQ (44100.0f / 512.0f)

#define SNARE_REAL_DECAY_FLOOR 0.001f
#define SNARE_REAL_DUR_MIN 0.08f
#define SNARE_REAL_DUR_MAX 0.55f

/* other01 -> mild playback-pitch transpose around the natural rate; the
 * only meaningful second control available for a single-morph capture
 * with no other exposed parameter in the python reference. */
#define SNARE_REAL_PITCH_MULT_MIN 0.5f
#define SNARE_REAL_PITCH_MULT_MAX 2.0f

typedef struct {
	DrumSharedFilter filt;

	float phase;
	int   sample_idx;
	int   n_samples;
	float amp_env;
	float amp_mul;

	float duration_s;    /* from set_decay */
	float pitch_mult;    /* from set_other */
	float phase_inc;     /* recomputed on trigger from duration_s/pitch_mult */
} SnareRealState;

static void snare_real_init(void *state_v)
{
	SnareRealState *st = (SnareRealState *)state_v;
	memset(st, 0, sizeof(*st));
	drum_shared_filter_init(&st->filt);
	st->duration_s = CAPTURE_SNARE_REAL_TOTAL_DURATION_S;
	st->pitch_mult = 1.0f;
}

static void snare_real_trigger(void *state_v, float pitch)
{
	(void)pitch; /* captured single-morph voice has no per-note transposition input */
	SnareRealState *st = (SnareRealState *)state_v;

	st->phase = 0.0f;
	st->sample_idx = 0;
	st->n_samples = (int)(st->duration_s * DRUM_VOICE_SAMPLE_RATE);
	if (st->n_samples < 1) st->n_samples = 1;

	float freq = SNARE_REAL_NATURAL_FREQ * st->pitch_mult;
	st->phase_inc = freq * (float)DRUM_CAPTURE_TABLE_LEN / DRUM_VOICE_SAMPLE_RATE;

	st->amp_env = 1.0f;
	st->amp_mul = powf(SNARE_REAL_DECAY_FLOOR, 1.0f / (float)st->n_samples);
}

static void snare_real_render(void *state_v, float *out, int n)
{
	SnareRealState *st = (SnareRealState *)state_v;

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->n_samples) {
			out[i] = 0.0f;
			continue;
		}

		float v = drum_capture_morph_step(&kCaptureSnareRealTables[0][0], CAPTURE_SNARE_REAL_N_FRAMES,
		                                   st->phase_inc, st->n_samples, &st->phase, &st->sample_idx);
		out[i] = v * st->amp_env;
		st->amp_env *= st->amp_mul;
	}

	drum_shared_filter_process(&st->filt, out, n);
}

static void snare_real_set_filter(void *state_v, float cutoff01)
{
	SnareRealState *st = (SnareRealState *)state_v;
	drum_shared_filter_set_cutoff(&st->filt, cutoff01);
}

static void snare_real_set_decay(void *state_v, float decay01)
{
	SnareRealState *st = (SnareRealState *)state_v;
	if (decay01 < 0.0f) decay01 = 0.0f;
	if (decay01 > 1.0f) decay01 = 1.0f;
	st->duration_s = SNARE_REAL_DUR_MIN + decay01 * (SNARE_REAL_DUR_MAX - SNARE_REAL_DUR_MIN);
}

static void snare_real_set_other(void *state_v, float other01)
{
	SnareRealState *st = (SnareRealState *)state_v;
	if (other01 < 0.0f) other01 = 0.0f;
	if (other01 > 1.0f) other01 = 1.0f;
	st->pitch_mult = SNARE_REAL_PITCH_MULT_MIN + other01 * (SNARE_REAL_PITCH_MULT_MAX - SNARE_REAL_PITCH_MULT_MIN);
}

const DrumVoiceOps drum_voice_capture_snare_real = {
	.init       = snare_real_init,
	.trigger    = snare_real_trigger,
	.render     = snare_real_render,
	.set_filter = snare_real_set_filter,
	.set_decay  = snare_real_set_decay,
	.set_other  = snare_real_set_other,
	.state_size = sizeof(SnareRealState),
};
