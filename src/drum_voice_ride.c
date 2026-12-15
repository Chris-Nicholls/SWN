/*
 * drum_voice_ride.c
 *
 * Ride cymbal: a noise burst into a damped feedback delay network, tuned
 * against measurements of real ride recordings and then voiced by ear.
 *
 * Why this structure (from the measurements):
 *   - A real ride's spectrum is hundreds of partials a few tens of Hz
 *     apart. Four delay lines with ~1,900 samples between them have a mode
 *     every ~25 Hz, and the Hadamard mixing scatters those inharmonically
 *     (no comb pitch). 40 explicit resonators could not get near this.
 *   - High frequencies die first (references: T60 above 6 kHz 0.3-2.4 s,
 *     below 1.5 kHz 5-27 s). Shelving filters in each loop set that
 *     frequency-dependent decay (Jot's design).
 *   - A ride is brightest the instant the stick lands, so the burst is
 *     heard directly as well as feeding the network.
 *   - A fixed network's modes are razor-thin lines with deep gaps between
 *     them, heard as clang. The delays wander and the mixing matrix wobbles
 *     to smear the lines and fill the gaps.
 *
 * Hits add energy to a network that is still ringing, with a fresh noise
 * burst each time, so no two hits are alike and the wash builds up over a
 * pattern as a real ride's does.
 *
 * Controls:
 *   filter -> tone: gentle 6 dB/oct low-pass, open at the top
 *   decay  -> overall ring time
 *   other  -> strike zone: 0 bell .. 0.5 bow .. 1 edge
 *   pitch  -> cymbal size: scales every delay, and the stick and damping
 *             filter corners the other way (semitones, held to -5 .. +12:
 *             anything lower would need longer delay lines)
 *   set_velocity -> level and stick brightness of the new hit only, so a
 *             ghost note doesn't duck the previous hit's tail
 *
 * The knob positions it was voiced at are its registry defaults (see
 * kRideDefaults in drum_voice.c).
 *
 * Ported from the version behind the "Ride audition" page, leaving out two
 * parts its final voicing has switched off: the 20 tuned body partials
 * (hum*, beat*, glide* -- they read as pitched) and the pre-shaped stick
 * table (tab_mix). Drop those lines when pasting a voicing from that page.
 *
 * Needs ~11 kB of state, nearly all delay lines, so only channels with a
 * DRUM_VOICE_STATE_BYTES_LARGE buffer can hold it.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "drum_fast_math.h"
#include "drum_voice.h"

/* Velocity in -> strike strength. The useful range turned out to be the
 * bottom half of the old scale, so full velocity now strikes as 0.5 did. */
#define RIDE_VEL_SCALE 0.5f
#define RIDE_BLOCK 48   /* the module renders 48-sample blocks; the sizzle flutter steps once per block */

#ifndef RIDE_LINES
#define RIDE_LINES 4   /* 8 also builds; tuned, 4 matched the references as well at ~60% of the CPU */
#endif
#if RIDE_LINES == 8

/* Nominal delay lengths (samples at 48 kHz): mutually prime, 2.0-7.9 ms. */
static const uint16_t kRideLen[RIDE_LINES] = { 97, 131, 167, 211, 251, 293, 331, 379 };

/* Output and input sign patterns: spread the burst over all the network's
 * eigenmodes and keep the sum from cancelling. */
static const float kRideOut[RIDE_LINES] = { 1, -1, 1, 1, -1, 1, -1, -1 };
static const float kRideIn[RIDE_LINES]  = { 1, 1, -1, 1, -1, -1, 1, -1 };
#define RIDE_LEN_SUM    (97 + 131 + 167 + 211 + 251 + 293 + 331 + 379)
#define RIDE_HAD_NORM   0.35355339f   /* 1/sqrt(8) */
#elif RIDE_LINES == 4
/* same total delay (so the same mode density), half the lines */
static const uint16_t kRideLen[RIDE_LINES] = { 331, 419, 509, 601 };
static const float kRideOut[RIDE_LINES] = { 1, -1, 1, 1 };
static const float kRideIn[RIDE_LINES]  = { 1, 1, -1, 1 };
#define RIDE_LEN_SUM    (331 + 419 + 509 + 601)
#define RIDE_HAD_NORM   0.5f
#else
#error "RIDE_LINES must be 4 or 8"
#endif

/* velocity anchors (after RIDE_VEL_SCALE): soft, medium, hard */
#define RIDE_V_SOFT 0.11f
#define RIDE_V_MED  0.25f
#define RIDE_V_HARD 0.5f

#define RIDE_PITCH_MIN  -5.0f
#define RIDE_PITCH_MAX  12.0f
#define RIDE_MAX_SCALE   1.36f    /* >= 2^(5/12): longest delay at the lowest size */
#define RIDE_MAX_SCALE_PCT 136
#define RIDE_MOD_MAX     8        /* samples of headroom for delay wander */

/* Buffer: every line at its longest, plus modulation headroom. */
#define RIDE_BUF_TOTAL  (RIDE_LEN_SUM * RIDE_MAX_SCALE_PCT / 100 + RIDE_LINES * (RIDE_MOD_MAX + 5))

typedef struct RideVoicing {
	float len_scale;      /* nominal delay scale (mode density) */
	float t60_min;        /* decay knob at 0: low-frequency T60 (s) */
	float t60_max;        /* decay knob at 1 */
	float t60_mid_ratio;  /* T60 of the mid plateau / T60 at DC */
	float t60_hf_ratio;   /* T60 of the top plateau / T60 at DC */
	float damp_lo_hz;     /* corner: long low end -> mid plateau */
	float damp_hi_hz;     /* corner: mid plateau -> top plateau */
	float burst_ms;       /* noise burst decay time constant */
	float burst_lp_hz;    /* stick contact: burst low-pass (velocity scales it) */
	float burst_hp_hz;    /* burst high-pass: how little low end the strike puts in */
	float eq_hz;          /* one peaking EQ band on the burst (so on what the network */
	float eq_db;          /* is struck with): centre, gain, Q. The reference ride's  */
	float eq_q;           /* strike is weak at 1-2 kHz apart from a few partials.   */
	float in_gain;        /* burst -> network */
	float net_lp_hz;      /* extra low-pass on the network's input only: the tail is fed
	                       * darker than the attack is heard */
	float direct;         /* burst heard directly (the stick) */
	float stick;          /* the burst's top end above the contact low-pass, heard directly */
	float wash;           /* early sizzle: noise heard directly, dying faster than the network */
	float wash_ms;        /* its decay time constant */
	float wash_hp_hz;     /* its high-pass corner */
	float mod_depth;      /* delay wander, samples */
	float mod_even;       /* depth on lines 0,2 relative to lines 1,3 */
	float mod_rate;       /* wander rate, Hz (lines get spread multiples) */
	float lowcut_hz;      /* output low-shelf corner */
	float lowcut;         /* 0..1: how much below the corner is removed */
	float body_vexp;      /* the thump follows velocity^body_vexp (1 = in step) */
	float burst_soft_db;  /* burst level at a soft strike, dB re plain velocity scaling */
	float burst_hard_db;  /* the same at a hard strike (velocity 1) */
	float thump;          /* low thump at the hit: low-passed noise, heard directly */
	float thump_hz;       /* its low-pass corner */
	float thump_ms;       /* its decay; it rises in a quarter of that (the references'
	                       * low thump peaks ~10 ms after the stick, not at it) */
	float vary;           /* hit-to-hit variation: scales every per-hit random amount */
	float sz_amt;         /* sustained sizzle: noise fed into the network at a level that
	                       * follows the network's own low/mid level */
	float sz_hp_hz;       /* its high-pass corner */
	float sz_env_hz;      /* low-pass that picks the low/mid level it follows */
	float sz_dir;         /* the same sizzle heard directly (keeps its flutter) */
	float fl_depth;       /* sizzle flutter: depth of the slow random level wobble */
	float fl_hz;          /* its rate */
	float vel_bright;     /* how much softer hits darken the stick contact (0 = not at all;
	                       * the reference rides' soft and medium strikes are nearly as
	                       * bright as their hard ones, only quieter) */
	float mx_depth;       /* mixing wobble: random rotation of line pairs after the
	                       * Hadamard, in turns (0 = a fixed matrix) */
	float mx_hz;          /* how fast the rotation wanders */
	float level_track;    /* output gain follows pitch: 2^(level_track * pitch / 12) */
	float out_gain;
} RideVoicing;

#define RIDE_VOICING_DEFAULTS { \
	.len_scale     = 0.948f, \
	.t60_min       = 1.68f, \
	.t60_max       = 28.3f, \
	.t60_mid_ratio = 0.545f, \
	.t60_hf_ratio  = 0.0486f, \
	.damp_lo_hz    = 6450.0f, \
	.damp_hi_hz    = 8640.0f, \
	.burst_ms      = 6.0f, \
	.burst_lp_hz   = 24000.0f, \
	.burst_hp_hz   = 1040.0f, \
	.eq_hz         = 1180.0f, \
	.eq_db         = -21.2f, \
	.eq_q          = 2.98f, \
	.in_gain       = 0.348f, \
	.net_lp_hz     = 14300.0f, \
	.direct        = 0.467f, \
	.stick         = 0.408f, \
	.wash          = 0.0f, \
	.wash_ms       = 55.4f, \
	.wash_hp_hz    = 1640.0f, \
	.mod_depth     = 0.662f, \
	.mod_rate      = 1.23f, \
	.mod_even      = 1.0f, \
	.lowcut_hz     = 150.0f, \
	.lowcut        = 0.181f, \
	.burst_soft_db = -6.92f, \
	.burst_hard_db = -0.877f, \
	.body_vexp     = 1.13f, \
	.thump         = 1.02f, \
	.thump_ms      = 12.1f, \
	.thump_hz      = 151.0f, \
	.vary          = 1.52f, \
	.sz_amt        = 0.935f, \
	.sz_hp_hz      = 5560.0f, \
	.sz_env_hz     = 200.0f, \
	.sz_dir        = 0.0f, \
	.fl_depth      = 0.0f, \
	.fl_hz         = 1.0f, \
	.vel_bright    = 0.479f, \
	.mx_depth      = 0.0497f, \
	.mx_hz         = 13.6f, \
	.level_track   = -0.7f, \
	.out_gain      = 1.25f, \
}

#ifdef RIDE_TUNABLE
RideVoicing ride_voicing = RIDE_VOICING_DEFAULTS;
uint32_t    ride_voicing_gen;
#else
static const RideVoicing ride_voicing = RIDE_VOICING_DEFAULTS;
#endif
#define RV ride_voicing

typedef struct {
	uint16_t base[RIDE_LINES];   /* start of each line's segment in buf */
	uint16_t cap[RIDE_LINES];    /* segment length */
	uint16_t wr[RIDE_LINES];     /* write index within the segment */
	float    len[RIDE_LINES];    /* current read delay (fractional on modulated lines) */
	float    len0[RIDE_LINES];   /* unmodulated delay for the current size */

	/* loop loss: two shelves,
	 *   out = ghf*o + (gmid-ghf)*lp_hi(o) + (gdc-gmid)*lp_lo(o)
	 * so DC sees gdc, between the corners gmid, above both ghf.
	 * (A third, "air" shelf above ~10 kHz was tried; tuned against the
	 * references it always ended up switched off.) */
	float ghf[RIDE_LINES], gd_hi[RIDE_LINES], gd_lo[RIDE_LINES], dlo_a, dhi_a;
	float lpl[RIDE_LINES], lph[RIDE_LINES];

	float mod_ph[RIDE_LINES];             /* wander LFO phase (turns) */
	float ap_y[RIDE_LINES];               /* allpass-interpolator state */

	float th_a, th_z;   /* thump low-pass */
	float th_e1, th_e2, th_d1, th_d2;   /* thump envelope: e1 - e2 rises, then falls */

	/* burst */
	float burst_env, burst_dec;
	float burst_end, wash_end, th_end;   /* envelopes stop 80 dB below where the last hit put them */
	float wash_env, wash_dec, wash_hp_a, wash_hp_x1, wash_hp_y1;
	float net_lp_a, net_lp_z;
	float sz_hp_a, sz_lp_a, sz_env_a;
	float sz_lp1, sz_lp2, sz_env, sz_hx, sz_hy;
	float fl_a, fl_norm, fl_z;   /* flutter: one-pole-smoothed per-block noise */
	float mx_a, mx_norm, mx_z[RIDE_LINES / 2];   /* mixing wobble, same scheme */
	float burst_lp, burst_lp_a;
	float burst_hp_x1, burst_hp_y1, burst_hp_a;
	float eq_b0, eq_b1, eq_b2, eq_a1, eq_a2, eq_s1, eq_s2;   /* burst EQ, transposed DF2 */
	float stick_w;   /* this hit's stick level */

	/* output */
	float lc_z, lc_a;
	float tone_z, tone_a;

	uint32_t rng;

	float decay01, other01, filter01, velocity, pitch;
	float built_pitch, built_decay01;
	float fscale;   /* 2^(pitch/12): filter corners follow the cymbal's size */
	float level_comp; /* keeps the level roughly even across the pitch range */
	uint32_t built_gen;
	int built, active;

	/* Last, so the small fields above stay within reach of the M7's
	 * immediate-offset loads (+-1 KB) instead of each needing an add. */
	float buf[RIDE_BUF_TOTAL];
} RideState;

static float ride_clampf(float x, float lo, float hi)
{
	return x < lo ? lo : (x > hi ? hi : x);
}

static inline float ride_noise(RideState *st)
{
	uint32_t x = st->rng;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	st->rng = x;
	return (float)(int32_t)x * (1.0f / 2147483648.0f);
}

/* exp(-u) for small u >= 0: exact to float precision for u < ~0.05. */
static inline float ride_exp_small(float u)
{
	return 1.0f - u * (1.0f - u * (0.5f - u * (1.0f / 6.0f)));
}

/* log2 for control-rate use (no libm needed in the wasm build): exponent
 * from the bits, mantissa by a quartic; error < 1e-4. */
static float ride_log2f(float x)
{
	union { float f; uint32_t u; } v = { x };
	float e = (float)((int)((v.u >> 23) & 255) - 127);
	v.u = (v.u & 0x007FFFFFu) | 0x3F800000u;
	float m = v.f;
	return e + (-1.7417939f + (2.8212026f + (-1.4699568f + (0.44717955f - 0.056570851f * m) * m) * m) * m);
}

/* one-pole low-pass coefficient for a corner in Hz */
static inline float ride_lp_coef(float hz)
{
	float w = 6.2831853f * hz / DRUM_VOICE_SAMPLE_RATE;
	if (w > 3.0f) w = 3.0f;
	return drum_fast_expf(-w);
}

static int ride_needs_build(const RideState *st)
{
#ifdef RIDE_TUNABLE
	if (st->built_gen != ride_voicing_gen) return 1;
#endif
	return !st->built || st->built_pitch != st->pitch || st->built_decay01 != st->decay01;
}

static void ride_build(RideState *st)
{
	float p = ride_clampf(st->pitch, RIDE_PITCH_MIN, RIDE_PITCH_MAX);
	st->fscale = drum_fast_exp2f(p * (1.0f / 12.0f));
	/* keep the level even across the pitch range; with the current
	 * voicing the raw level already moves under 0.15 dB per semitone */
	st->level_comp = drum_fast_exp2f(p * RV.level_track * (1.0f / 12.0f));
	float scale = RV.len_scale / st->fscale;
	float t60 = RV.t60_min * drum_fast_exp2f(st->decay01 * ride_log2f(RV.t60_max / RV.t60_min));

	for (int i = 0; i < RIDE_LINES; i++) {
		float m = (float)kRideLen[i] * scale;
		float lim = (float)st->cap[i] - (float)RIDE_MOD_MAX - 3.0f;
		if (m > lim) m = lim;
		if (m < 8.0f) m = 8.0f;
		st->len0[i] = m;
		if (!st->built) st->len[i] = m;

		/* per-pass gains for the two decay times */
		float u = 6.9077553f * m / (DRUM_VOICE_SAMPLE_RATE * t60);
		float gdc  = ride_exp_small(u);
		float gmid = ride_exp_small(u / RV.t60_mid_ratio);
		float ghf  = ride_exp_small(u / RV.t60_hf_ratio);
		st->ghf[i] = ghf;
		st->gd_hi[i] = gmid - ghf;
		st->gd_lo[i] = gdc - gmid;
	}

	{
		/* RBJ peaking EQ */
		float f0 = ride_clampf(RV.eq_hz * st->fscale, 50.0f, 16000.0f);
		float w = f0 / DRUM_VOICE_SAMPLE_RATE;
		float sw = drum_fast_sin_turns(w), cw = drum_fast_sin_turns(w + 0.25f);
		float A = drum_fast_exp2f(RV.eq_db * 0.0830482f);   /* 10^(dB/40) */
		float al = sw / (2.0f * ride_clampf(RV.eq_q, 0.1f, 10.0f));
		float a0 = 1.0f / (1.0f + al / A);
		st->eq_b0 = (1.0f + al * A) * a0;
		st->eq_b1 = -2.0f * cw * a0;
		st->eq_b2 = (1.0f - al * A) * a0;
		st->eq_a1 = -2.0f * cw * a0;
		st->eq_a2 = (1.0f - al / A) * a0;
	}
	st->th_a = ride_lp_coef(RV.thump_hz * st->fscale);
	st->th_d1 = ride_exp_small(1.0f / (RV.thump_ms * 0.001f * DRUM_VOICE_SAMPLE_RATE));
	st->th_d2 = ride_exp_small(4.0f / (RV.thump_ms * 0.001f * DRUM_VOICE_SAMPLE_RATE));
	st->dlo_a = ride_lp_coef(RV.damp_lo_hz * st->fscale);
	st->dhi_a = ride_lp_coef(RV.damp_hi_hz * st->fscale);
	st->wash_hp_a = ride_lp_coef(RV.wash_hp_hz * st->fscale);
	st->net_lp_a = ride_lp_coef(RV.net_lp_hz * st->fscale);
	st->sz_hp_a = ride_lp_coef(RV.sz_hp_hz * st->fscale);
	st->sz_lp_a = ride_lp_coef(RV.sz_env_hz * st->fscale);
	st->sz_env_a = ride_lp_coef(8.0f);   /* level follower: ~20 ms */
	{
		/* flutter runs once per 48-sample block; normalise the smoothed
		 * uniform noise (std 1/sqrt(3)) back to unit std */
		float w = 6.2831853f * RV.fl_hz * (float)RIDE_BLOCK / DRUM_VOICE_SAMPLE_RATE;
		if (w > 3.0f) w = 3.0f;
		float a = drum_fast_expf(-w);
		st->fl_a = a;
		st->fl_norm = 1.7320508f / sqrtf((1.0f - a) / (1.0f + a));
	}
	{
		float w = 6.2831853f * RV.mx_hz * (float)RIDE_BLOCK / DRUM_VOICE_SAMPLE_RATE;
		if (w > 3.0f) w = 3.0f;
		float a = drum_fast_expf(-w);
		st->mx_a = a;
		st->mx_norm = 1.7320508f / sqrtf((1.0f - a) / (1.0f + a));
	}
	st->wash_dec = ride_exp_small(1.0f / (RV.wash_ms * 0.001f * DRUM_VOICE_SAMPLE_RATE));
	st->lc_a = ride_lp_coef(RV.lowcut_hz);

	st->built_pitch = st->pitch;
	st->built_decay01 = st->decay01;
#ifdef RIDE_TUNABLE
	st->built_gen = ride_voicing_gen;
#endif
	st->built = 1;
}

static void ride_set_filter(void *state_v, float cutoff01)
{
	RideState *st = (RideState *)state_v;
	st->filter01 = ride_clampf(cutoff01, 0.0f, 1.0f);
	st->tone_a = (st->filter01 >= 0.98f) ? 0.0f
	           : ride_lp_coef(1200.0f * drum_fast_exp2f(st->filter01 * 4.2f));
}

static void ride_set_decay(void *state_v, float decay01)
{
	((RideState *)state_v)->decay01 = ride_clampf(decay01, 0.0f, 1.0f);
}

static void ride_set_other(void *state_v, float other01)
{
	((RideState *)state_v)->other01 = ride_clampf(other01, 0.0f, 1.0f);
}

static void ride_set_velocity(void *state_v, float vel)
{
	((RideState *)state_v)->velocity = ride_clampf(vel, 0.0f, 1.5f);
}

static void ride_trigger(void *state_v, float pitch)
{
	RideState *st = (RideState *)state_v;
	st->pitch = pitch;
	if (ride_needs_build(st))
		ride_build(st);

	float vel  = st->velocity * RIDE_VEL_SCALE;
	float zone = st->other01;
	float bell = 1.0f - ride_clampf(zone * 2.0f, 0.0f, 1.0f);
	float edge = ride_clampf(zone * 2.0f - 1.0f, 0.0f, 1.0f);

	/* Bell: shorter, brighter contact. Edge: longer, darker. Velocity
	 * brightens a little (the references change brightness only slightly
	 * with velocity, except at the softest layer). Every hit also lands a
	 * little differently: contact brightness, contact time, how much low
	 * end the strike puts in and how loud the tick is all move by random
	 * amounts scaled by `vary`. */
	const float vr = RV.vary;
	float lp_hz = RV.burst_lp_hz * st->fscale * (1.0f - RV.vel_bright * (1.0f - ride_clampf(vel, 0.0f, 1.0f)))
	            * (1.0f + 0.4f * bell - 0.35f * edge) * (1.0f + 0.10f * vr * ride_noise(st));
	st->burst_lp_a = ride_lp_coef(lp_hz);
	st->burst_hp_a = ride_lp_coef(RV.burst_hp_hz * st->fscale * (1.0f + 0.25f * vr * ride_noise(st)));
	st->stick_w = ride_clampf(1.0f + 0.3f * vr * ride_noise(st), 0.0f, 2.0f);

	float ms = RV.burst_ms * (1.0f - 0.4f * bell + 0.8f * edge) * (1.0f + 0.15f * vr * ride_noise(st));
	st->burst_dec = ride_exp_small(1.0f / (ms * 0.001f * DRUM_VOICE_SAMPLE_RATE));
	/* Velocity position between the anchors, in log velocity: u = -1 at
	 * soft, 0 at medium, +1 at hard (held outside -1 .. 1.3). */
	float bvel = vel > 1e-4f ? RIDE_V_MED * drum_fast_exp2f(RV.body_vexp * ride_log2f(vel * (1.0f / RIDE_V_MED))) : 0.0f;
	float lv = vel > 1e-4f ? ride_log2f(vel * (1.0f / RIDE_V_MED)) : -20.0f;
	float u = lv < 0.0f ? lv * (1.0f / 1.1844246f) : lv;   /* log2(0.25/0.11) */
	if (u < -1.0f) u = -1.0f;
	if (u > 1.3f) u = 1.3f;
	float bdb = u < 0.0f ? -u * RV.burst_soft_db : u * RV.burst_hard_db;
	float bgain = vel * drum_fast_exp2f(bdb * 0.16609640f);   /* dB -> amplitude */
	st->th_e1 += bvel;
	st->th_end = 1e-4f * st->th_e1;
	st->th_e2 += bvel;
	st->burst_env += bgain;
	st->wash_env += bgain;
	st->burst_end = 1e-4f * st->burst_env;
	st->wash_end = 1e-4f * st->wash_env;
	st->active = 1;
}

/* Read one delay line for m samples (allpass-fractional), damp it, and
 * write what goes into the mixing into v[0..m). Every delay is at least m
 * samples, so nothing read here is written in the same chunk: the lines
 * can be read one at a time with their state in registers, and the read
 * point wraps at most once, so the run is split there instead of testing
 * every sample. */
static inline void ride_read_line(const float *seg, int cap, int *rd, float *ap, float *prev,
                                  float *lpl, float *lph, float eta, float dlo_a, float dhi_a,
                                  float g0, float g2, float g3, float *v, int m)
{
	int r = *rd;
	float a = *ap, p = *prev, ll = *lpl, lh = *lph;
	int s = 0;
	while (s < m) {
		int run = cap - r;
		if (run > m - s) run = m - s;
		const float *src = seg + r;
		for (int k = 0; k < run; k++) {
			float cur = src[k];
			float o = eta * (cur - a) + p;
			a = o;
			p = cur;
			ll = o + dlo_a * (ll - o);
			lh = o + dhi_a * (lh - o);
			v[s + k] = g0 * o + g2 * lh + g3 * ll;
		}
		s += run;
		r += run;
		if (r >= cap) r = 0;
	}
	*rd = r; *ap = a; *prev = p; *lpl = ll; *lph = lh;
}

#define RIDE_CHUNK 48   /* longest run the lines are read ahead for */

static void ride_render(void *state_v, float *out, int n)
{
	RideState *st = (RideState *)state_v;

	if (!st->active) {
		memset(out, 0, (size_t)n * sizeof(float));
		return;
	}
	if (ride_needs_build(st))
		ride_build(st);

	/* Delay wander: advance each modulated line's LFO once per block and
	 * hold its delay for the block. The delay moves by at most ~0.02
	 * samples per block, so the steps are far below anything audible,
	 * and the fractional-delay coefficient (a division) is computed once
	 * per block, not per sample. Every line wanders at its own rate;
	 * the even lines by mod_even times as much. */
	const float depth = ride_clampf(RV.mod_depth, 0.0f, (float)RIDE_MOD_MAX);
	const float depth_even = depth * ride_clampf(RV.mod_even, 0.0f, 1.0f);

	/* Block-local copies: the delay-buffer stores are float stores, so
	 * with the state in the struct the compiler would have to reload all
	 * of it after every write. */
	float lpl[RIDE_LINES], lph[RIDE_LINES];
	float g0[RIDE_LINES], g2[RIDE_LINES], g3[RIDE_LINES];
	float eta[RIDE_LINES], ap[RIDE_LINES], prev[RIDE_LINES];
	int rd[RIDE_LINES], wr[RIDE_LINES], cap[RIDE_LINES];
	float *seg[RIDE_LINES];
	/* Parts switched off in the voicing cost nothing: in the firmware the
	 * voicing is a constant, so these tests are settled at compile time
	 * and the code for an unused part is left out. */
	const int wash_on = RV.wash != 0.0f;
	int min_di = RIDE_CHUNK;
	for (int i = 0; i < RIDE_LINES; i++) {
		float d = st->len0[i];
		float rate = RV.mod_rate * (0.6f + 0.27f * (float)i);
		st->mod_ph[i] += rate * (float)n / DRUM_VOICE_SAMPLE_RATE;
		if (st->mod_ph[i] >= 1.0f) st->mod_ph[i] -= 1.0f;
		d += ((i & 1) ? depth : depth_even) * drum_fast_sin_turns(st->mod_ph[i]);
		st->len[i] = d;
		/* First-order allpass interpolation: unity gain at every
		 * frequency. Linear interpolation would low-pass every pass round
		 * the loop and strip the top end out of the tail within a second.
		 * The fraction is kept in [0.5, 1.5), so eta stays in (-0.2, 0.34]:
		 * the filter's pole is never near the unit circle. */
		int di = (int)(d - 0.5f);
		if (di < min_di) min_di = di;
		float fr = d - (float)di;
		eta[i] = (1.0f - fr) / (1.0f + fr);
		seg[i] = &st->buf[st->base[i]];
		cap[i] = st->cap[i];
		wr[i] = st->wr[i];
		int r = wr[i] - di;
		if (r < 0) r += cap[i];
		int r1 = r - 1;
		if (r1 < 0) r1 += cap[i];
		rd[i] = r;
		prev[i] = seg[i][r1];
		ap[i] = st->ap_y[i];
		lpl[i] = st->lpl[i]; lph[i] = st->lph[i];
		g0[i] = st->ghf[i]; g2[i] = st->gd_hi[i]; g3[i] = st->gd_lo[i];
	}

	const float in_gain = RV.in_gain, direct = RV.direct, out_gain = RV.out_gain * st->level_comp;
	const float lc_amt = RV.lowcut, lc_a = st->lc_a, tone_a = st->tone_a;
	const float dlo_a = st->dlo_a, dhi_a = st->dhi_a, stick = RV.stick * st->stick_w;
	const float bl_a = st->burst_lp_a, bh_a = st->burst_hp_a, b_dec = st->burst_dec;
	const float th_a = st->th_a, thump = RV.thump, th_d1 = st->th_d1, th_d2 = st->th_d2;
	const float e_b0 = st->eq_b0, e_b1 = st->eq_b1, e_b2 = st->eq_b2, e_a1 = st->eq_a1, e_a2 = st->eq_a2;
	float e_s1 = st->eq_s1, e_s2 = st->eq_s2;
	float th_z = st->th_z, th_e1 = st->th_e1, th_e2 = st->th_e2;
	float b_env = st->burst_env, b_lp = st->burst_lp, b_hx = st->burst_hp_x1, b_hy = st->burst_hp_y1;
	float lc_z = st->lc_z, tone_z = st->tone_z;
	const float wash_lvl = RV.wash, w_dec = st->wash_dec, wh_a = st->wash_hp_a;
	float w_env = st->wash_env, w_hx = st->wash_hp_x1, w_hy = st->wash_hp_y1;
	const float b_end = st->burst_end, w_end = st->wash_end, th_end = st->th_end;
	const float nl_a = st->net_lp_a;
	float nl_z = st->net_lp_z;
	/* sizzle flutter: a new random step each block, smoothed */
	{
		float r = ride_noise(st);
		st->fl_z = r + st->fl_a * (st->fl_z - r);
	}
	float flut = 1.0f + RV.fl_depth * st->fl_norm * st->fl_z;
	if (flut < 0.0f) flut = 0.0f;
	const float sz_amt = RV.sz_amt * flut, sz_dir = RV.sz_dir * flut, sz_hp_a = st->sz_hp_a, sz_lp_a = st->sz_lp_a, sz_env_a = st->sz_env_a;
	float sz_lp1 = st->sz_lp1, sz_lp2 = st->sz_lp2, sz_env = st->sz_env, sz_hx = st->sz_hx, sz_hy = st->sz_hy;
	float energy = 0.0f;

	/* Mixing wobble. A real cymbal's modes are not fixed: energy keeps
	 * moving between them, so each spectral line is smeared over a few Hz
	 * and the gaps between lines fill in. A fixed feedback matrix gives
	 * razor-thin lines with 30-40 dB gaps (the "clang"). Rotating pairs of
	 * lines by a small random angle after the Hadamard keeps the matrix
	 * orthogonal (no energy gained or lost) but moves energy between the
	 * network's modes. The angle is held for the block; cos/sin are
	 * renormalised so the rotation is exactly lossless. */
	float mc[RIDE_LINES / 2], ms[RIDE_LINES / 2];
	for (int k = 0; k < RIDE_LINES / 2; k++) {
		float r = ride_noise(st);
		st->mx_z[k] = r + st->mx_a * (st->mx_z[k] - r);
		float ang = RV.mx_depth * st->mx_norm * st->mx_z[k];
		float c = drum_fast_sin_turns(ang + 0.25f), sn = drum_fast_sin_turns(ang);
		float g = 1.0f / sqrtf(c * c + sn * sn);
		mc[k] = c * g;
		ms[k] = sn * g;
	}

	float vb[RIDE_LINES][RIDE_CHUNK];
	const int chunk = min_di < 1 ? 1 : min_di;
	for (int s0 = 0; s0 < n; s0 += chunk) {
	const int m = (n - s0 < chunk) ? n - s0 : chunk;
	/* read every line for this chunk (allpass-fractional), damp */
	for (int i = 0; i < RIDE_LINES; i++)
		ride_read_line(seg[i], cap[i], &rd[i], &ap[i], &prev[i], &lpl[i], &lph[i], eta[i],
		               dlo_a, dhi_a, g0[i], g2[i], g3[i], vb[i], m);
	for (int s = s0; s < s0 + m; s++) {
		/* stick: noise burst, contact low-pass, then high-pass */
		float x = 0.0f, xd = 0.0f, xs = 0.0f, xt = 0.0f;
		if (b_env > b_end) {
			float nz = ride_noise(st) * b_env;
			b_env *= b_dec;
			b_lp = nz + bl_a * (b_lp - nz);
			float hp = bh_a * (b_hy + b_lp - b_hx);
			b_hx = b_lp;
			b_hy = hp;
			x = e_b0 * hp + e_s1;
			e_s1 = e_b1 * hp - e_a1 * x + e_s2;
			e_s2 = e_b2 * hp - e_a2 * x;
			xd = x;
			xs = nz - b_lp;
		} else {
			b_env = 0.0f;
			e_s1 = e_s2 = 0.0f;
		}
		if (th_e1 > th_end) {
			float tn = ride_noise(st) * (th_e1 - th_e2);
			th_e1 *= th_d1;
			th_e2 *= th_d2;
			th_z = tn + th_a * (th_z - tn);
			xt = th_z;
		} else {
			th_e1 = th_e2 = 0.0f;
		}

		float v[RIDE_LINES];
#pragma GCC unroll 8
		for (int i = 0; i < RIDE_LINES; i++) v[i] = vb[i][s - s0];

		/* output tap, before mixing */
		float y = 0.0f;
#pragma GCC unroll 8
		for (int i = 0; i < RIDE_LINES; i++) y += kRideOut[i] * v[i];
		energy += y * y;

		/* fast Hadamard, normalised by RIDE_HAD_NORM below */
#pragma GCC unroll 8
		for (int h = 1; h < RIDE_LINES; h <<= 1)
#pragma GCC unroll 8
			for (int i = 0; i < RIDE_LINES; i += h << 1)
#pragma GCC unroll 8
				for (int j = i; j < i + h; j++) {
					float p = v[j], q = v[j + h];
					v[j] = p + q;
					v[j + h] = p - q;
				}

#pragma GCC unroll 4
		for (int k = 0; k < RIDE_LINES / 2; k++) {
			float p = v[k], q = v[k + RIDE_LINES / 2];
			v[k] = mc[k] * p - ms[k] * q;
			v[k + RIDE_LINES / 2] = ms[k] * p + mc[k] * q;
		}

		/* Sustained sizzle. In a real cymbal the low vibration keeps
		 * pushing energy up into the top, so the sizzle lasts as long as
		 * the body rings (the references' top end drops fast for the
		 * first ~0.5 s, then only 2-15 dB from 1 to 3 s). Follow the
		 * network's low/mid level (two one-poles, so the injected top
		 * barely feeds its own follower) and feed that much high-passed
		 * noise back in. The follower also carries the body's slow
		 * beating, which becomes shimmer in the top. */
		sz_lp1 = y + sz_lp_a * (sz_lp1 - y);
		sz_lp2 = sz_lp1 + sz_lp_a * (sz_lp2 - sz_lp1);
		sz_env = fabsf(sz_lp2) + sz_env_a * (sz_env - fabsf(sz_lp2));
		float sn = ride_noise(st);
		float sh = sz_hp_a * (sz_hy + sn - sz_hx);
		sz_hx = sn;
		sz_hy = sh;

		nl_z = x + nl_a * (nl_z - x);
		float szs = sz_env * sh;
		float xin = nl_z * in_gain + sz_amt * szs;
#pragma GCC unroll 8
		for (int i = 0; i < RIDE_LINES; i++)
			vb[i][s - s0] = v[i] * RIDE_HAD_NORM + kRideIn[i] * xin;   /* written back below */

		y = y * RIDE_HAD_NORM + direct * xd + stick * xs + sz_dir * szs + thump * xt;

		/* early sizzle: high-passed noise straight to the output, dying
		 * well before the network does (the references lose most of
		 * their top in the first few hundred ms, then hold their shape) */
		if (wash_on && w_env > w_end) {
			float wn = ride_noise(st) * w_env;
			w_env *= w_dec;
			float wh = wh_a * (w_hy + wn - w_hx);
			w_hx = wn;
			w_hy = wh;
			y += wash_lvl * wh;
		} else {
			w_env = 0.0f;
		}

		/* low shelf: take some of what is below the corner away */
		lc_z = y + lc_a * (lc_z - y);
		y -= lc_amt * lc_z;

		tone_z = y + tone_a * (tone_z - y);

		float o = tone_z * out_gain;
		float a = fabsf(o);
		if (a > 0.7f) {
			float lim = 0.7f + 0.3f * drum_fast_tanhf((a - 0.7f) * (1.0f / 0.3f));
			o = (o < 0.0f) ? -lim : lim;
		}
		out[s] = o;
	}
	/* write the chunk into the lines, in at most two runs per line */
	for (int i = 0; i < RIDE_LINES; i++) {
		int w0 = wr[i], k = 0;
		while (k < m) {
			int run = cap[i] - w0;
			if (run > m - k) run = m - k;
			memcpy(&seg[i][w0], &vb[i][k], (size_t)run * sizeof(float));
			k += run;
			w0 += run;
			if (w0 >= cap[i]) w0 = 0;
		}
		wr[i] = w0;
	}
	}

	for (int i = 0; i < RIDE_LINES; i++) {
		st->wr[i] = (uint16_t)wr[i];
		st->ap_y[i] = ap[i];
		st->lpl[i] = lpl[i]; st->lph[i] = lph[i];
	}
	st->wash_env = w_env; st->wash_hp_x1 = w_hx; st->wash_hp_y1 = w_hy;
	st->net_lp_z = nl_z;
	st->sz_lp1 = sz_lp1; st->sz_lp2 = sz_lp2; st->sz_env = sz_env; st->sz_hx = sz_hx; st->sz_hy = sz_hy;
	st->burst_env = b_env; st->burst_lp = b_lp;
	st->th_z = th_z; st->th_e1 = th_e1; st->th_e2 = th_e2;
	st->eq_s1 = e_s1; st->eq_s2 = e_s2;
	st->burst_hp_x1 = b_hx; st->burst_hp_y1 = b_hy;
	st->lc_z = lc_z; st->tone_z = tone_z;

	if (energy < 1e-12f * (float)n && b_env == 0.0f && w_env == 0.0f && th_e1 == 0.0f) {
		memset(st->buf, 0, sizeof(st->buf));
		memset(st->lpl, 0, sizeof(st->lpl));
		memset(st->ap_y, 0, sizeof(st->ap_y));
		memset(st->lph, 0, sizeof(st->lph));
		st->lc_z = st->tone_z = st->net_lp_z = 0.0f;
		st->sz_lp1 = st->sz_lp2 = st->sz_env = st->sz_hx = st->sz_hy = 0.0f;
		st->active = 0;
	}
}

static void ride_init(void *state_v)
{
	RideState *st = (RideState *)state_v;
	memset(st, 0, sizeof(*st));

	int off = 0;
	for (int i = 0; i < RIDE_LINES; i++) {
		st->base[i] = (uint16_t)off;
		st->cap[i] = (uint16_t)((float)kRideLen[i] * RIDE_MAX_SCALE + RIDE_MOD_MAX + 4);
		off += st->cap[i];
		st->mod_ph[i] = 0.137f * (float)i;
	}

	st->rng      = 0x2F6B91D3u;
	st->decay01  = 0.6f;
	st->other01  = 0.5f;
	st->velocity = 1.0f;
	ride_set_filter(st, 1.0f);
	ride_build(st);
}

_Static_assert(sizeof(RideState) <= DRUM_VOICE_STATE_BYTES_LARGE, "ride state outgrew its channel buffer");

const DrumVoiceOps drum_voice_ride = {
	.init         = ride_init,
	.trigger      = ride_trigger,
	.render       = ride_render,
	.set_filter   = ride_set_filter,
	.set_decay    = ride_set_decay,
	.set_other    = ride_set_other,
	.set_velocity = ride_set_velocity,
	.state_size   = sizeof(RideState),
};
