/*
 * drum_voice_hat.c
 *
 * One hi-hat played from two channels. The closed-hat and open-hat
 * channels are two ways of hitting the same pair of cymbals: there is a
 * single ringing body, and a single "openness" that glides between 0
 * (clamped shut) and 1 (open). Nothing is ever reset or choked:
 *
 *   - a hit on either channel adds energy to whatever is still ringing;
 *   - a closed hit also pulls the openness to 0, so the open sound that is
 *     already in the body loses its ring and turns into the closed sound,
 *     passing through the half-open sizzle on the way;
 *   - an open hit lets it open again.
 *
 * The body is the ride's structure (see drum_voice_ride.c for why): noise
 * bursts into four cross-mixed delay lines whose filters set how long each
 * part of the spectrum rings, with a slow random wobble in the mixing so it
 * doesn't ring like a comb. The lines are shorter, and the ring times are
 * recomputed every block from the openness -- that is the morph.
 *
 * Each channel's knobs describe its own end of the glide, and everything in
 * between is interpolated:
 *   filter -> tone: dark and full .. bright and thin
 *   decay  -> ring time at this end (closed 25-300 ms, open 0.5-8 s)
 *   other  -> closed: how long the hat takes to close, 4 ms snap .. 250 ms
 *             open: how far it opens, half-open sizzle .. wide open wash
 *   pitch  -> cymbal size, taken from whichever channel hit last (semitones,
 *             held to -7 .. +12: lower would need longer delay lines)
 *
 * Output: the body is rendered once per block, and the two channels share
 * it out between them -- all of it to whichever was hit last, crossfaded
 * over a few ms -- so each channel's level and mute work as usual. With
 * only one of the two channels on this voice, that channel gets everything.
 *
 * Interrupts: init() and set_*() run in the main loop while the audio
 * interrupt may be rendering the same body for the other channel. They only
 * store single words in hat_panel that the interrupt picks up; HatBody
 * belongs to trigger/close/render.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "drum_fast_math.h"
#include "drum_voice.h"

enum { HAT_CLOSED, HAT_OPEN, HAT_ROLES };

#define HAT_BLOCK      48     /* longest render call the two channels can share */
#define HAT_LINES      4
#define HAT_PITCH_MIN  -7.0f
#define HAT_PITCH_MAX  12.0f
#define HAT_MOD_DEPTH  0.6f   /* delay wander, samples */

/* Delay lengths in samples at pitch 0 (mutually prime), and each line's
 * share of the buffer: 1.5 = 2^(7/12) for the lowest pitch, plus headroom. */
static const uint16_t kHatLen[HAT_LINES] = { 211, 283, 353, 431 };
#define HAT_CAP(len)   ((len) * 3 / 2 + 8)
#define HAT_BUF_TOTAL  (HAT_CAP(211) + HAT_CAP(283) + HAT_CAP(353) + HAT_CAP(431))
static const float kHatOut[HAT_LINES] = { 1, -1, 1, 1 };
static const float kHatIn[HAT_LINES]  = { 1, 1, -1, 1 };

/* The two ends of the glide. */
typedef struct {
	float t60_min, t60_max;   /* decay knob range, s */
	float lo_ratio, hf_ratio; /* ring time below ~700 Hz and above ~10 kHz, relative to the middle */
	float burst_ms;           /* stick contact */
	float burst_hp_hz;        /* how little low end the stick puts in */
	float in_gain;            /* stick -> body */
	float direct;             /* stick heard directly */
} HatEnd;

static const HatEnd kHatEnd[HAT_ROLES] = {
	[HAT_CLOSED] = { .t60_min = 0.025f, .t60_max = 0.30f, .lo_ratio = 0.55f, .hf_ratio = 0.75f,
	                 .burst_ms = 2.5f, .burst_hp_hz = 4800.0f, .in_gain = 1.40f, .direct = 0.80f },
	[HAT_OPEN]   = { .t60_min = 0.5f,   .t60_max = 8.0f,  .lo_ratio = 1.15f, .hf_ratio = 0.60f,
	                 .burst_ms = 5.0f, .burst_hp_hz = 3000.0f, .in_gain = 0.40f, .direct = 0.40f },
};

#define HAT_DAMP_LO_HZ   700.0f
#define HAT_DAMP_HI_HZ   10000.0f
#define HAT_SIZZLE       1.8f     /* the cymbals rattling on each other, loudest half open */
#define HAT_SIZZLE_HP_HZ 5000.0f
#define HAT_CHICK        0.35f    /* contact noise when it closes without being hit */
#define HAT_OPEN_MS      2.0f     /* time constants: opening, and handing over between channels */
#define HAT_SHARE_MS     2.0f
#define HAT_MX_DEPTH     0.045f   /* mixing wobble, turns */
#define HAT_MX_HZ        13.6f
#define HAT_OUT_GAIN     3.0f

typedef struct {
	float filter, decay, other;
} HatKnobs;

/* What the main loop writes, apart from the body so that only these few
 * bytes need initialising from flash. The knobs outlive a channel moving to
 * another voice, so a lone open hat still knows how to close. */
static struct {
	volatile HatKnobs knobs[HAT_ROLES];
	volatile float velocity[HAT_ROLES];
	volatile uint8_t reset_req;
	/* A rendered block this role hasn't collected yet. Still set when the
	 * next block is due, it means no channel is playing that role. */
	volatile uint8_t owed[HAT_ROLES];
} hat_panel = {
	.knobs    = { [HAT_CLOSED] = { 0.55f, 0.50f, 0.35f }, [HAT_OPEN] = { 0.50f, 0.45f, 0.70f } },
	.velocity = { 1.0f, 1.0f },
	.owed     = { 1, 1 },
};

typedef struct {
	uint8_t ready, active;
	uint32_t rng;

	float open, open_target;      /* the openness, and where it is heading */
	float share, share_target;    /* how much of the output is the open channel's */
	float close_ms;

	float burst_env, burst_dec, burst_end, burst_hp_a, burst_lp_a;
	float burst_lp, burst_hx, burst_hy;
	float in_gain, direct;

	float pitch;
	float len[HAT_LINES];         /* delay for the current pitch */
	float len_next[HAT_LINES];    /* differs from len until that line has crossed over */
	float ap[HAT_LINES], lpl[HAT_LINES], lph[HAT_LINES];
	float mod_ph[HAT_LINES];
	float mx_z[HAT_LINES / 2];
	uint16_t wr[HAT_LINES];

	float sz_env, sz_hx, sz_hy;
	float hp_z, lp_z1, lp_z2;

	float out[HAT_BLOCK];         /* the block both channels take their share of */
	float sh0, sh1;               /* the open share at its start and end */
	float buf[HAT_BUF_TOTAL];
} HatBody;

static HatBody hat_body;

/* What each channel holds is only its place at the shared body. */
typedef struct {
	uint32_t unused;   /* the interface wants a non-empty state */
} HatState;

static inline float hat_clampf(float x, float lo, float hi)
{
	return x < lo ? lo : (x > hi ? hi : x);
}

static inline float hat_lerp(float a, float b, float t)
{
	return a + (b - a) * t;
}

static inline float hat_noise(HatBody *b)
{
	uint32_t x = b->rng;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	b->rng = x;
	return (float)(int32_t)x * (1.0f / 2147483648.0f);
}

/* one-pole low-pass coefficient for a corner in Hz */
static inline float hat_lp_coef(float hz)
{
	float w = 6.2831853f * hz / DRUM_VOICE_SAMPLE_RATE;
	return drum_fast_expf(-(w > 3.0f ? 3.0f : w));
}

/* per-sample (or, with `step` samples, per-step) decay for a time constant */
static inline float hat_decay_coef(float ms, float step)
{
	return drum_fast_expf(-step / (ms * 0.001f * DRUM_VOICE_SAMPLE_RATE));
}

/* Where an open hit takes the openness: the open channel's "other". */
static inline float hat_open_position(void)
{
	return 0.35f + 0.65f * hat_panel.knobs[HAT_OPEN].other;
}

static void hat_set_size(HatBody *b, float pitch)
{
	pitch = hat_clampf(pitch, HAT_PITCH_MIN, HAT_PITCH_MAX);
	b->pitch = pitch;
	float scale = drum_fast_exp2f(-pitch * (1.0f / 12.0f));
	for (int i = 0; i < HAT_LINES; i++)
		b->len_next[i] = (float)kHatLen[i] * scale;
}

static void hat_silence(HatBody *b)
{
	memset(b->buf, 0, sizeof(b->buf));
	memset(b->ap,  0, sizeof(b->ap));
	memset(b->lpl, 0, sizeof(b->lpl));
	memset(b->lph, 0, sizeof(b->lph));
	b->burst_env = b->burst_lp = b->burst_hx = b->burst_hy = 0.0f;
	b->sz_env = b->sz_hx = b->sz_hy = 0.0f;
	b->hp_z = b->lp_z1 = b->lp_z2 = 0.0f;
	b->active = 0;
}

/* First use, or a channel has just picked the voice while the other isn't
 * on it: start from silence rather than from a tail frozen mid-ring. */
static void hat_prepare(HatBody *b, int role)
{
	if (hat_panel.reset_req && hat_panel.owed[!role]) {
		hat_panel.reset_req = 0;
		b->ready = 0;
	}
	if (b->ready)
		return;

	hat_silence(b);
	if (!b->rng)
		b->rng = 0x5A3C69E1u;
	for (int i = 0; i < HAT_LINES; i++)
		b->mod_ph[i] = 0.137f * (float)i;
	hat_set_size(b, 0.0f);
	memcpy(b->len, b->len_next, sizeof(b->len));
	b->open  = b->open_target  = 0.0f;
	b->share = b->share_target = (role == HAT_OPEN) ? 1.0f : 0.0f;
	b->close_ms = 20.0f;
	b->ready = 1;
}

static void hat_start_close(HatBody *b)
{
	b->open_target = 0.0f;
	b->close_ms = 4.0f * drum_fast_exp2f(hat_panel.knobs[HAT_CLOSED].other * 5.97f);   /* 4 .. 250 ms */
}

static void hat_burst(HatBody *b, int role, float gain)
{
	const HatEnd *e = &kHatEnd[role];
	float fscale = drum_fast_exp2f(b->pitch * (1.0f / 12.0f));
	float vel = hat_clampf(gain, 0.0f, 1.0f);

	/* Every hit lands a little differently, and softer ones are duller. */
	b->burst_lp_a = hat_lp_coef(16000.0f * fscale * (0.45f + 0.55f * vel) * (1.0f + 0.12f * hat_noise(b)));
	b->burst_hp_a = hat_lp_coef(e->burst_hp_hz * fscale * (1.0f + 0.25f * hat_noise(b)));
	b->burst_dec  = hat_decay_coef(e->burst_ms * (1.0f + 0.2f * hat_noise(b)), 1.0f);
	b->direct     = e->direct * (1.0f + 0.3f * hat_noise(b));
	b->in_gain    = e->in_gain;
	b->burst_env += gain;
	b->burst_end  = 1e-4f * b->burst_env;
	b->active = 1;
}

static void hat_trigger(int role, float pitch)
{
	HatBody *b = &hat_body;
	hat_prepare(b, role);
	hat_panel.reset_req = 0;   /* too late now: it would take this hit with it */
	hat_set_size(b, pitch);

	if (role == HAT_OPEN)
		b->open_target = hat_open_position();
	else
		hat_start_close(b);
	b->share_target = (role == HAT_OPEN) ? 1.0f : 0.0f;

	hat_burst(b, role, hat_panel.velocity[role]);
}

/* The closed channel fired but isn't playing this voice: the foot comes
 * down without a stick. Contact noise scales with what is ringing. */
static void hat_open_close(void *state)
{
	HatBody *b = &hat_body;
	(void)state;
	hat_prepare(b, HAT_OPEN);
	if (b->open_target == 0.0f)
		return;
	hat_start_close(b);
	if (b->active)
		hat_burst(b, HAT_CLOSED, HAT_CHICK * hat_clampf(b->sz_env * 40.0f, 0.0f, 1.0f));
}

/* Read n samples of a line at a fixed fractional delay (first-order
 * allpass: no top-end loss per pass, unlike linear interpolation). Every
 * delay is longer than a block, so nothing read here is written in it. */
static void hat_read(const float *seg, int cap, int wr, float delay, float *ap, float *v, int n)
{
	int di = (int)(delay - 0.5f);
	float fr = delay - (float)di;
	float eta = (1.0f - fr) / (1.0f + fr);
	int r = wr - di;
	if (r < 0) r += cap;
	float prev = seg[r ? r - 1 : cap - 1], a = *ap;

	for (int s = 0; s < n; ) {
		int run = cap - r;
		if (run > n - s) run = n - s;
		for (int k = 0; k < run; k++) {
			float cur = seg[r + k];
			a = eta * (cur - a) + prev;
			prev = cur;
			v[s + k] = a;
		}
		s += run;
		r += run;
		if (r >= cap) r = 0;
	}
	*ap = a;
}

static void hat_render_body(HatBody *b, int n)
{
	float *out = b->out;
	const float step = (float)n;

	if (!b->active) {
		b->open = b->open_target;
		b->share = b->sh0 = b->sh1 = b->share_target;
		memset(out, 0, (size_t)n * sizeof(float));
		return;
	}

	/* ── Where the hat is now ── */
	{
		float ms = (b->open_target > b->open) ? HAT_OPEN_MS : b->close_ms;
		b->open = b->open_target + hat_decay_coef(ms, step) * (b->open - b->open_target);
		if (fabsf(b->open - b->open_target) < 1e-3f) b->open = b->open_target;

		b->sh0 = b->share;
		b->share = b->share_target + hat_decay_coef(HAT_SHARE_MS, step) * (b->share - b->share_target);
		if (fabsf(b->share - b->share_target) < 1e-3f) b->share = b->share_target;
		b->sh1 = b->share;
	}
	const float o = b->open;
	const HatEnd *ec = &kHatEnd[HAT_CLOSED], *eo = &kHatEnd[HAT_OPEN];
	const float fscale = drum_fast_exp2f(b->pitch * (1.0f / 12.0f));

	/* ── Ring times for this openness ──
	 * Interpolated as 1/T60 would leave the hat sounding closed for most of
	 * the glide, and as T60 sounding open; the log is even to the ear. */
	float gdc[HAT_LINES], gmid[HAT_LINES], ghf[HAT_LINES];
	{
		static const float kLog2Range[HAT_ROLES] = { 3.5849625f, 4.0f };   /* log2(t60_max / t60_min) */
		float lc = -5.3219281f + hat_panel.knobs[HAT_CLOSED].decay * kLog2Range[HAT_CLOSED];   /* log2(0.025) */
		float lo = -1.0f       + hat_panel.knobs[HAT_OPEN].decay   * kLog2Range[HAT_OPEN];     /* log2(0.5) */
		/* The open ring time is reached at the open position, wherever
		 * that is set, so the two open knobs don't fight over it. */
		float u = hat_clampf(o / hat_open_position(), 0.0f, 1.0f);
		float t60 = drum_fast_exp2f(hat_lerp(lc, lo, u));
		float k  = -6.9077553f / (DRUM_VOICE_SAMPLE_RATE * t60);
		float kl = k / hat_lerp(ec->lo_ratio, eo->lo_ratio, o);
		float kh = k / hat_lerp(ec->hf_ratio, eo->hf_ratio, o);
		for (int i = 0; i < HAT_LINES; i++) {
			gdc[i]  = drum_fast_expf(kl * b->len[i]);
			gmid[i] = drum_fast_expf(k  * b->len[i]);
			ghf[i]  = drum_fast_expf(kh * b->len[i]);
		}
	}
	const float dlo_a = hat_lp_coef(HAT_DAMP_LO_HZ * fscale);
	const float dhi_a = hat_lp_coef(HAT_DAMP_HI_HZ * fscale);

	/* ── Read and damp the lines ── */
	float vb[HAT_LINES][HAT_BLOCK];
	float *seg[HAT_LINES];
	int cap[HAT_LINES];
	int crossing = 0;
	for (int i = 0, off = 0; i < HAT_LINES; i++) {
		seg[i] = &b->buf[off];
		cap[i] = HAT_CAP(kHatLen[i]);
		off += cap[i];

		b->mod_ph[i] += (0.75f + 0.33f * (float)i) * step / DRUM_VOICE_SAMPLE_RATE;
		if (b->mod_ph[i] >= 1.0f) b->mod_ph[i] -= 1.0f;
		float wander = HAT_MOD_DEPTH * drum_fast_sin_turns(b->mod_ph[i]);

		float ap_old = b->ap[i];
		hat_read(seg[i], cap[i], b->wr[i], b->len[i] + wander, &b->ap[i], vb[i], n);

		/* A new pitch crossfades to its new delay, one line per block: no
		 * click in the ring, and no block pays for more than one extra read. */
		if (!crossing && b->len[i] != b->len_next[i]) {
			float nv[HAT_BLOCK];
			crossing = 1;
			b->len[i] = b->len_next[i];
			b->ap[i] = ap_old;
			hat_read(seg[i], cap[i], b->wr[i], b->len[i] + wander, &b->ap[i], nv, n);
			for (int s = 0; s < n; s++)
				vb[i][s] += (nv[s] - vb[i][s]) * ((float)(s + 1) / step);
		}

		float ll = b->lpl[i], lh = b->lph[i];
		const float g0 = ghf[i], g2 = gmid[i] - ghf[i], g3 = gdc[i] - gmid[i];
		for (int s = 0; s < n; s++) {
			float x = vb[i][s];
			ll = x + dlo_a * (ll - x);
			lh = x + dhi_a * (lh - x);
			vb[i][s] = g0 * x + g2 * lh + g3 * ll;
		}
		b->lpl[i] = ll;
		b->lph[i] = lh;
	}

	/* Mixing wobble: a small lossless rotation of line pairs, held for the block. */
	float mc[HAT_LINES / 2], ms[HAT_LINES / 2];
	{
		float a = drum_fast_expf(-6.2831853f * HAT_MX_HZ * step / DRUM_VOICE_SAMPLE_RATE);
		float norm = 1.7320508f * sqrtf((1.0f + a) / (1.0f - a));
		for (int k = 0; k < HAT_LINES / 2; k++) {
			float r = hat_noise(b);
			b->mx_z[k] = r + a * (b->mx_z[k] - r);
			float ang = HAT_MX_DEPTH * norm * b->mx_z[k];
			float c = drum_fast_sin_turns(ang + 0.25f), sn = drum_fast_sin_turns(ang);
			float g = 1.0f / sqrtf(c * c + sn * sn);
			mc[k] = c * g;
			ms[k] = sn * g;
		}
	}

	/* ── Output tone and sizzle for this openness ── */
	const float tone = hat_lerp(hat_panel.knobs[HAT_CLOSED].filter, hat_panel.knobs[HAT_OPEN].filter, o);
	const float hp_a = hat_lp_coef(250.0f * drum_fast_exp2f(tone * 4.6f));
	const float lp_a = (tone > 0.98f) ? 0.0f : hat_lp_coef(5000.0f * drum_fast_exp2f(tone * 2.8f));
	const float sz_hp_a = hat_lp_coef(HAT_SIZZLE_HP_HZ * fscale);
	const float sz_env_a = hat_decay_coef(6.0f, 1.0f);
	/* 0 shut, 1 at half open, 0.3 wide open: the plates have to be close
	 * enough to touch and loose enough to bounce. */
	const float sizzle = HAT_SIZZLE * (o < 0.5f ? 4.0f * o * (1.0f - o) : 1.0f - 1.4f * (o - 0.5f));

	const float in_gain = b->in_gain, direct = b->direct;
	const float bl_a = b->burst_lp_a, bh_a = b->burst_hp_a, b_dec = b->burst_dec, b_end = b->burst_end;
	float b_env = b->burst_env, b_lp = b->burst_lp, b_hx = b->burst_hx, b_hy = b->burst_hy;
	float sz_env = b->sz_env, sz_hx = b->sz_hx, sz_hy = b->sz_hy;
	float hp_z = b->hp_z, lp_z1 = b->lp_z1, lp_z2 = b->lp_z2;
	float energy = 0.0f;

	for (int s = 0; s < n; s++) {
		float x = 0.0f;
		if (b_env > b_end) {
			float nz = hat_noise(b) * b_env;
			b_env *= b_dec;
			b_lp = nz + bl_a * (b_lp - nz);
			x = bh_a * (b_hy + b_lp - b_hx);
			b_hx = b_lp;
			b_hy = x;
		} else {
			b_env = 0.0f;
		}

		const float v0 = vb[0][s], v1 = vb[1][s], v2 = vb[2][s], v3 = vb[3][s];
		float y = 0.5f * (kHatOut[0] * v0 + kHatOut[1] * v1 + kHatOut[2] * v2 + kHatOut[3] * v3);
		energy += y * y;

		/* Hadamard, then the wobble's rotation, then the stick */
		const float p = v0 + v1, q = v0 - v1, r = v2 + v3, t = v2 - v3;
		const float h0 = 0.5f * (p + r), h1 = 0.5f * (q + t), h2 = 0.5f * (p - r), h3 = 0.5f * (q - t);
		const float xin = in_gain * x;
		vb[0][s] = mc[0] * h0 - ms[0] * h2 + kHatIn[0] * xin;
		vb[1][s] = mc[1] * h1 - ms[1] * h3 + kHatIn[1] * xin;
		vb[2][s] = ms[0] * h0 + mc[0] * h2 + kHatIn[2] * xin;
		vb[3][s] = ms[1] * h1 + mc[1] * h3 + kHatIn[3] * xin;

		/* Sizzle: high-passed noise at the body's own level. Heard
		 * directly and never fed back, so it can't sustain itself. */
		float ay = fabsf(y);
		sz_env = ay + sz_env_a * (sz_env - ay);
		float sn = hat_noise(b);
		sz_hy = sz_hp_a * (sz_hy + sn - sz_hx);
		sz_hx = sn;

		y += direct * x + sizzle * sz_env * sz_hy;

		hp_z = y + hp_a * (hp_z - y);
		y -= hp_z;
		lp_z1 = y + lp_a * (lp_z1 - y);
		lp_z2 = lp_z1 + lp_a * (lp_z2 - lp_z1);

		float g = lp_z2 * HAT_OUT_GAIN;
		float a = fabsf(g);
		if (a > 0.7f) {
			a = 0.7f + 0.3f * drum_fast_tanhf((a - 0.7f) * (1.0f / 0.3f));
			g = (g < 0.0f) ? -a : a;
		}
		out[s] = g;
	}

	for (int i = 0; i < HAT_LINES; i++) {
		int w = b->wr[i], k = 0;
		while (k < n) {
			int run = cap[i] - w;
			if (run > n - k) run = n - k;
			memcpy(&seg[i][w], &vb[i][k], (size_t)run * sizeof(float));
			k += run;
			w += run;
			if (w >= cap[i]) w = 0;
		}
		b->wr[i] = (uint16_t)w;
	}

	b->burst_env = b_env; b->burst_lp = b_lp; b->burst_hx = b_hx; b->burst_hy = b_hy;
	b->sz_env = sz_env; b->sz_hx = sz_hx; b->sz_hy = sz_hy;
	b->hp_z = hp_z; b->lp_z1 = lp_z1; b->lp_z2 = lp_z2;

	if (energy < 1e-11f * step && b_env == 0.0f && sz_env < 1e-5f)
		hat_silence(b);
}

static void hat_render(int role, float *out, int n)
{
	HatBody *b = &hat_body;

	while (n > 0) {
		int m = n > HAT_BLOCK ? HAT_BLOCK : n;

		hat_prepare(b, role);
		if (!hat_panel.owed[role]) {
			if (hat_panel.reset_req) hat_panel.reset_req--;
			hat_render_body(b, m);
			/* still owed the last block: nobody is playing the other role */
			if (hat_panel.owed[!role])
				b->sh0 = b->sh1 = (role == HAT_OPEN) ? 1.0f : 0.0f;
			hat_panel.owed[!role] = 1;
		} else {
			hat_panel.owed[role] = 0;
		}

		float g = (role == HAT_OPEN) ? b->sh0 : 1.0f - b->sh0;
		float d = (role == HAT_OPEN) ? b->sh1 - b->sh0 : b->sh0 - b->sh1;
		d /= (float)m;
		for (int s = 0; s < m; s++) {
			g += d;
			out[s] = b->out[s] * g;
		}
		out += m;
		n -= m;
	}
}

static void hat_init(int role)
{
	hat_panel.reset_req = 2;   /* blocks: the first may still find the other role's flag stale */
	hat_panel.owed[role] = 0;
}

#define HAT_ROLE_OPS(name, role) \
	static void name##_init(void *s)                { (void)s; hat_init(role); } \
	static void name##_trigger(void *s, float p)    { (void)s; hat_trigger(role, p); } \
	static void name##_render(void *s, float *o, int n) { (void)s; hat_render(role, o, n); } \
	static void name##_filter(void *s, float v)     { (void)s; hat_panel.knobs[role].filter = hat_clampf(v, 0.0f, 1.0f); } \
	static void name##_decay(void *s, float v)      { (void)s; hat_panel.knobs[role].decay  = hat_clampf(v, 0.0f, 1.0f); } \
	static void name##_other(void *s, float v)      { (void)s; hat_panel.knobs[role].other  = hat_clampf(v, 0.0f, 1.0f); } \
	static void name##_velocity(void *s, float v)   { (void)s; hat_panel.velocity[role] = hat_clampf(v, 0.0f, 1.5f); }

HAT_ROLE_OPS(hat_c, HAT_CLOSED)
HAT_ROLE_OPS(hat_o, HAT_OPEN)

const DrumVoiceOps drum_voice_hat_closed = {
	.init         = hat_c_init,
	.trigger      = hat_c_trigger,
	.render       = hat_c_render,
	.set_filter   = hat_c_filter,
	.set_decay    = hat_c_decay,
	.set_other    = hat_c_other,
	.state_size   = sizeof(HatState),
	.set_velocity = hat_c_velocity,
};

const DrumVoiceOps drum_voice_hat_open = {
	.init         = hat_o_init,
	.trigger      = hat_o_trigger,
	.render       = hat_o_render,
	.set_filter   = hat_o_filter,
	.set_decay    = hat_o_decay,
	.set_other    = hat_o_other,
	.state_size   = sizeof(HatState),
	.set_velocity = hat_o_velocity,
	.close        = hat_open_close,
};
