/*
 * drum_voice_capture_crash_shiny.c
 *
 * Port of capture_crash_shiny_hybrid() from
 * drum_prototype/render_wavetable_drums.py: a one-shot captured wavetable
 * transient (OS_SC_Crash_Shiny.wav sliced into 16 tables, played once via
 * continuous morph -- never looped, so no fixed-loop periodicity) that
 * crossfades into a calibrated tail made of 9 noise bands (each with its
 * own fitted level/decay, CAPTURE_CRASH_SHINY_Band in
 * inc/drum_capture_data/capture_crash_shiny.h) plus 4 narrow resonant
 * "modes" (auto-detected via find_resonant_modes(), damped by
 * mode_prominence_scale=0.3 same as the python reference's
 * generic_hybrid_capture default -- auto-detected modes tend to
 * over-represent resonance compared to the hand-verified original crash's
 * modes) riding on top.
 *
 * The tail bands/modes run (and their envelopes decay) from note-on
 * onward, same as the python reference -- they're just not audible in the
 * mix until the transient crossfades out, exactly matching
 * generic_hybrid_capture's own out[:t_start]/ramp/tail structure. This is
 * deliberately the long-ringing voice of the pair (source recording is
 * ~3.9s), hence the much larger duration constants below.
 *
 * Simplification vs. the python reference: see drum_voice_capture_crash.c's
 * header comment on the same absolute-level-calibration simplification.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_capture_data/capture_crash_shiny.h"
#include "drum_capture_dsp.h"
#include "drum_voice.h"
#include "drum_shared_filter.h"

#define CRASH_SHINY_TRANSIENT_FREQ    150.0f  /* one-shot playback pitch, a chosen Hz, not source-rate-derived */
#define CRASH_SHINY_TRANSIENT_MS      45.0f
#define CRASH_SHINY_XFADE_MS          25.0f

#define CRASH_SHINY_DEFAULT_DURATION_S 4.0f   /* ~source (3.93s) * 1.05, capped -- see file header */
#define CRASH_SHINY_DUR_MIN 1.5f
#define CRASH_SHINY_DUR_MAX 6.0f

/* other01 -> "size": shifts the transient pitch and every band/mode
 * center freq together, same convention as drum_voice_mpump_crash.c's
 * crash_set_other (small/bright <-> big/dark). */
#define CRASH_SHINY_FREQ_SCALE_MIN 0.6f
#define CRASH_SHINY_FREQ_SCALE_MAX 1.8f

#define CRASH_SHINY_MODE_Q 14.0f          /* matches generic_hybrid_capture's biquad_bandpass_signal(..., q=14) */
#define CRASH_SHINY_MODE_PROMINENCE_SCALE 0.3f /* auto-detected modes, damped -- see file header */

#define CRASH_SHINY_GAIN 0.5f             /* makeup gain, see file header */

typedef struct {
	DrumSharedFilter filt;

	float transient_phase;
	int   transient_sample_idx;
	float transient_phase_inc;
	int   n_transient_only;
	int   n_transient_xfade_end;

	DrumCaptureNoiseBand bands[CAPTURE_CRASH_SHINY_NUM_BANDS];
	DrumCaptureNoiseBand modes[CAPTURE_CRASH_SHINY_NUM_MODES];

	int sample_idx;
	int n_samples;

	float duration_s;   /* from set_decay */
	float freq_scale;   /* from set_other */
} CaptureCrashShinyState;

static float interp_linear(float x, const float *xs, const float *ys, int n)
{
	if (x <= xs[0]) return ys[0];
	if (x >= xs[n - 1]) return ys[n - 1];
	for (int i = 0; i < n - 1; i++) {
		if (x >= xs[i] && x <= xs[i + 1]) {
			float t = (x - xs[i]) / (xs[i + 1] - xs[i]);
			return ys[i] + t * (ys[i + 1] - ys[i]);
		}
	}
	return ys[n - 1];
}

static void crash_init(void *state_v)
{
	CaptureCrashShinyState *st = (CaptureCrashShinyState *)state_v;
	memset(st, 0, sizeof(*st));
	drum_shared_filter_init(&st->filt);
	st->duration_s = CRASH_SHINY_DEFAULT_DURATION_S;
	st->freq_scale = 1.0f;
}

static void crash_trigger(void *state_v, float pitch)
{
	(void)pitch; /* captured single-morph voice has no per-note transposition input */
	CaptureCrashShinyState *st = (CaptureCrashShinyState *)state_v;

	float band_centers[CAPTURE_CRASH_SHINY_NUM_BANDS];
	float band_levels[CAPTURE_CRASH_SHINY_NUM_BANDS];
	float band_rates[CAPTURE_CRASH_SHINY_NUM_BANDS];
	for (int i = 0; i < CAPTURE_CRASH_SHINY_NUM_BANDS; i++) {
		band_centers[i] = 0.5f * (kCaptureCrashShinyBands[i].lo_hz + kCaptureCrashShinyBands[i].hi_hz);
		band_levels[i]  = kCaptureCrashShinyBands[i].level_db0;
		band_rates[i]   = kCaptureCrashShinyBands[i].rate_db_per_sec;
	}

	float rate_scale = CRASH_SHINY_DEFAULT_DURATION_S / st->duration_s;

	st->transient_phase = 0.0f;
	st->transient_sample_idx = 0;
	float freq = CRASH_SHINY_TRANSIENT_FREQ * st->freq_scale;
	st->transient_phase_inc = freq * (float)DRUM_CAPTURE_TABLE_LEN / DRUM_VOICE_SAMPLE_RATE;
	st->n_transient_only = (int)(CRASH_SHINY_TRANSIENT_MS / 1000.0f * DRUM_VOICE_SAMPLE_RATE);
	st->n_transient_xfade_end = st->n_transient_only + (int)(CRASH_SHINY_XFADE_MS / 1000.0f * DRUM_VOICE_SAMPLE_RATE);

	for (int i = 0; i < CAPTURE_CRASH_SHINY_NUM_BANDS; i++) {
		float center = band_centers[i] * st->freq_scale;
		if (i == 0) {
			drum_capture_biquad_set_lowpass(&st->bands[i].bq, kCaptureCrashShinyBands[i].hi_hz * st->freq_scale, 0.707f);
		} else {
			float width = (kCaptureCrashShinyBands[i].hi_hz - kCaptureCrashShinyBands[i].lo_hz) * st->freq_scale;
			float q = center / width;
			drum_capture_biquad_set_bandpass(&st->bands[i].bq, center, q);
		}
		drum_capture_noise_band_init(&st->bands[i], 1000u + (uint32_t)i, band_levels[i], band_rates[i] * rate_scale);
	}

	for (int i = 0; i < CAPTURE_CRASH_SHINY_NUM_MODES; i++) {
		float mf = kCaptureCrashShinyModes[i].freq_hz * st->freq_scale;
		float local_level = interp_linear(kCaptureCrashShinyModes[i].freq_hz, band_centers, band_levels, CAPTURE_CRASH_SHINY_NUM_BANDS);
		float local_rate  = interp_linear(kCaptureCrashShinyModes[i].freq_hz, band_centers, band_rates, CAPTURE_CRASH_SHINY_NUM_BANDS);
		float level_db0 = local_level + kCaptureCrashShinyModes[i].prominence_db * CRASH_SHINY_MODE_PROMINENCE_SCALE;

		drum_capture_biquad_set_bandpass(&st->modes[i].bq, mf, CRASH_SHINY_MODE_Q);
		drum_capture_noise_band_init(&st->modes[i], 2000u + (uint32_t)i, level_db0, local_rate * rate_scale);
	}

	st->sample_idx = 0;
	st->n_samples = (int)(st->duration_s * DRUM_VOICE_SAMPLE_RATE);
	if (st->n_samples < 1) st->n_samples = 1;
}

static void crash_render(void *state_v, float *out, int n)
{
	CaptureCrashShinyState *st = (CaptureCrashShinyState *)state_v;

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->n_samples) {
			out[i] = 0.0f;
			continue;
		}

		float tail = 0.0f;
		for (int b = 0; b < CAPTURE_CRASH_SHINY_NUM_BANDS; b++)
			tail += drum_capture_noise_band_process1(&st->bands[b]);
		for (int m = 0; m < CAPTURE_CRASH_SHINY_NUM_MODES; m++)
			tail += drum_capture_noise_band_process1(&st->modes[m]);

		float value;
		if (st->sample_idx < st->n_transient_only) {
			float transient = drum_capture_morph_step(&kCaptureCrashShinyTables[0][0], CAPTURE_CRASH_SHINY_N_FRAMES,
			                                           st->transient_phase_inc, st->n_transient_xfade_end,
			                                           &st->transient_phase, &st->transient_sample_idx);
			value = transient;
		} else if (st->sample_idx < st->n_transient_xfade_end) {
			float transient = drum_capture_morph_step(&kCaptureCrashShinyTables[0][0], CAPTURE_CRASH_SHINY_N_FRAMES,
			                                           st->transient_phase_inc, st->n_transient_xfade_end,
			                                           &st->transient_phase, &st->transient_sample_idx);
			float ramp = (float)(st->sample_idx - st->n_transient_only) /
			             (float)(st->n_transient_xfade_end - st->n_transient_only);
			value = transient * (1.0f - ramp) + tail * ramp;
		} else {
			value = tail;
		}

		out[i] = value * CRASH_SHINY_GAIN;
		st->sample_idx++;
	}

	drum_shared_filter_process(&st->filt, out, n);
}

static void crash_set_filter(void *state_v, float cutoff01)
{
	CaptureCrashShinyState *st = (CaptureCrashShinyState *)state_v;
	drum_shared_filter_set_cutoff(&st->filt, cutoff01);
}

static void crash_set_decay(void *state_v, float decay01)
{
	CaptureCrashShinyState *st = (CaptureCrashShinyState *)state_v;
	if (decay01 < 0.0f) decay01 = 0.0f;
	if (decay01 > 1.0f) decay01 = 1.0f;
	st->duration_s = CRASH_SHINY_DUR_MIN + decay01 * (CRASH_SHINY_DUR_MAX - CRASH_SHINY_DUR_MIN);
}

static void crash_set_other(void *state_v, float other01)
{
	CaptureCrashShinyState *st = (CaptureCrashShinyState *)state_v;
	if (other01 < 0.0f) other01 = 0.0f;
	if (other01 > 1.0f) other01 = 1.0f;
	st->freq_scale = CRASH_SHINY_FREQ_SCALE_MIN + other01 * (CRASH_SHINY_FREQ_SCALE_MAX - CRASH_SHINY_FREQ_SCALE_MIN);
}

const DrumVoiceOps drum_voice_capture_crash_shiny = {
	.init       = crash_init,
	.trigger    = crash_trigger,
	.render     = crash_render,
	.set_filter = crash_set_filter,
	.set_decay  = crash_set_decay,
	.set_other  = crash_set_other,
	.state_size = sizeof(CaptureCrashShinyState),
};
