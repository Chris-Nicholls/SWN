/*
 * drum_capture_dsp.c
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>

#include "drum_capture_dsp.h"
#include "drum_voice.h"

void drum_capture_rng_seed(DrumCaptureRng *rng, uint32_t seed)
{
	rng->s = seed ? seed : 0xB5297A4Du;
}

float drum_capture_rng_uniform(DrumCaptureRng *rng)
{
	uint32_t x = rng->s;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rng->s = x;
	return ((float)(x & 0xFFFFFF) / (float)0x800000) - 1.0f;
}

float drum_capture_morph_step(const int16_t *tables, int n_frames, float phase_inc,
                               int scan_samples, float *phase, int *sample_idx)
{
	const int table_len = DRUM_CAPTURE_TABLE_LEN;
	float ph = *phase;
	int si = *sample_idx;

	int clamped_si = (si < scan_samples - 1) ? si : (scan_samples - 1);
	float m = (scan_samples > 1)
	        ? ((float)clamped_si / (float)(scan_samples - 1)) * (float)(n_frames - 1)
	        : 0.0f;
	int m0 = (int)m;
	if (m0 > n_frames - 1) m0 = n_frames - 1;
	int m1 = (m0 + 1 < n_frames) ? (m0 + 1) : (n_frames - 1);
	float frac_m = m - (float)m0;

	int idx0 = (int)ph % table_len;
	int idx1 = (idx0 + 1) % table_len;
	float frac_p = ph - (float)(int)ph;

	const int16_t *tA = tables + (size_t)m0 * table_len;
	const int16_t *tB = tables + (size_t)m1 * table_len;
	const float inv_scale = 1.0f / 32768.0f;
	float vA = ((float)tA[idx0] * (1.0f - frac_p) + (float)tA[idx1] * frac_p) * inv_scale;
	float vB = ((float)tB[idx0] * (1.0f - frac_p) + (float)tB[idx1] * frac_p) * inv_scale;
	float out = vA * (1.0f - frac_m) + vB * frac_m;

	ph += phase_inc;
	if (ph >= (float)table_len) ph -= (float)table_len;
	si++;

	*phase = ph;
	*sample_idx = si;
	return out;
}

/* Callers derive freq_hz from a baked band/mode center scaled by the
 * voice's own freq_scale (other01) knob, which can push a high band's
 * center past Nyquist -- clamp defensively so w0 never approaches/exceeds
 * pi (RBJ coefficients blow up/go unstable right at that edge). */
static float clamp_biquad_freq(float freq_hz)
{
	const float max_hz = 0.45f * DRUM_VOICE_SAMPLE_RATE;
	if (freq_hz < 20.0f) return 20.0f;
	if (freq_hz > max_hz) return max_hz;
	return freq_hz;
}

void drum_capture_biquad_set_bandpass(DrumCaptureBiquad *bq, float freq_hz, float q)
{
	freq_hz = clamp_biquad_freq(freq_hz);
	float w0 = 2.0f * (float)M_PI * freq_hz / DRUM_VOICE_SAMPLE_RATE;
	float cw0 = cosf(w0), sw0 = sinf(w0);
	float alpha = sw0 / (2.0f * q);

	float b0 = alpha, b1 = 0.0f, b2 = -alpha;
	float a0 = 1.0f + alpha, a1 = -2.0f * cw0, a2 = 1.0f - alpha;

	bq->b0 = b0 / a0;
	bq->b1 = b1 / a0;
	bq->b2 = b2 / a0;
	bq->a1 = a1 / a0;
	bq->a2 = a2 / a0;
}

void drum_capture_biquad_set_lowpass(DrumCaptureBiquad *bq, float freq_hz, float q)
{
	freq_hz = clamp_biquad_freq(freq_hz);
	float w0 = 2.0f * (float)M_PI * freq_hz / DRUM_VOICE_SAMPLE_RATE;
	float cw0 = cosf(w0), sw0 = sinf(w0);
	float alpha = sw0 / (2.0f * q);

	float b1 = 1.0f - cw0;
	float b0 = b1 * 0.5f, b2 = b0;
	float a0 = 1.0f + alpha, a1 = -2.0f * cw0, a2 = 1.0f - alpha;

	bq->b0 = b0 / a0;
	bq->b1 = b1 / a0;
	bq->b2 = b2 / a0;
	bq->a1 = a1 / a0;
	bq->a2 = a2 / a0;
}

void drum_capture_biquad_reset(DrumCaptureBiquad *bq)
{
	bq->z1 = 0.0f;
	bq->z2 = 0.0f;
}

float drum_capture_biquad_process1(DrumCaptureBiquad *bq, float x)
{
	float y = bq->b0 * x + bq->z1;
	bq->z1 = bq->b1 * x - bq->a1 * y + bq->z2;
	bq->z2 = bq->b2 * x - bq->a2 * y;
	return y;
}

void drum_capture_noise_band_init(DrumCaptureNoiseBand *nb, uint32_t seed,
                                   float level_db0, float rate_db_per_sec)
{
	drum_capture_rng_seed(&nb->rng, seed);
	drum_capture_biquad_reset(&nb->bq);
	nb->env = powf(10.0f, level_db0 / 20.0f);
	nb->decay_mul = powf(10.0f, rate_db_per_sec / (20.0f * DRUM_VOICE_SAMPLE_RATE));
}

float drum_capture_noise_band_process1(DrumCaptureNoiseBand *nb)
{
	float noise = drum_capture_rng_uniform(&nb->rng);
	float filtered = drum_capture_biquad_process1(&nb->bq, noise);
	float out = filtered * nb->env;
	nb->env *= nb->decay_mul;
	return out;
}
