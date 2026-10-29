/*
 * drum_preset.c - kit save/load slots on the PRESET encoder
 *
 * -----------------------------------------------------------------------------
 */

#include <stddef.h>
#include <string.h>

#include "drum_preset.h"
#include "drum_ui.h"
#include "drum_voice.h"
#include "euclid_pattern.h"
#include "led_cont.h"
#include "UI_conditioning.h"
#include "hardware_controls.h"
#include "params_lfo_period.h"
#include "math_util.h"
#include "drivers/flashram_spidma.h"
#include "flash_S25FL127.h"

/* Slots live at the start of sector 17 (the first 64kB sector after the
 * autosave's, in the old wavetable region -- unused since wavetable
 * capture/editing went). 16 x 512B = 8kB. DK05 moved them here from the
 * 256B slots in 4kB sector 15, which DK05's Turing loops no longer fit;
 * slots saved there by DK03/DK04 are still read (and converted) from
 * their old place until re-saved -- see read_kit(). Independent of the
 * old preset_manager's PRESET_SECTOR_START region, which serializes an
 * unrelated, pre-drum-station struct. */
#define DRUM_PRESET_SECTOR_ADDR	0x00020000u
#define DRUM_PRESET_SLOT_SIZE	512u
#define DRUM_PRESET_AREA_SIZE	(DRUM_PRESET_NUM_SLOTS * DRUM_PRESET_SLOT_SIZE)

#define DRUM_PRESET_LEGACY_SECTOR_ADDR	0x0000F000u	/* DK03/DK04 slots, read only */
#define DRUM_PRESET_LEGACY_SLOT_SIZE	256u

/* Bump this ("DK01" -> "DK02" -> ...) every time DrumKitPreset's layout
 * changes -- it's the only thing standing between an old, differently-
 * shaped blob already sitting in flash and this build silently reading
 * it under the new layout. grids_clock_divmult_id was appended to this
 * struct without a bump (see the Grids-mode-frozen bug below): loading
 * an autosave/slot written before that field existed left it reading
 * whatever raw bytes happened to follow the old, shorter struct in
 * flash -- on an erased/never-written sector that's 0xFFFFFFFF, which
 * as a float is NaN. calc_divmult_amount(NaN) -> grids_clock_rate
 * became NaN -> the (since replaced) fractional Grids step accumulator
 * was poisoned permanently, and every compare against a NaN is false
 * forever, so the shared Grids stepper never advances again: frozen
 * playhead, total silence, no crash. Every other field kept its
 * original offset (this one was appended at the end), which is why
 * only Grids' clock froze and everything else kept working. Bumping
 * this makes every existing slot and the autosave sector read back as
 * "not present" (magic mismatch) on the next boot -- hard defaults
 * take over instead of a differently-shaped blob, and everything
 * re-saves cleanly under the new magic once you next touch a control. */
#define DRUM_PRESET_MAGIC		0x444B3036u	/* "DK06" */

/* Older layouts still loaded (and converted) rather than rejected:
 * DK03 -> DK04 only added step edits and repacked a few floats,
 * DK04 -> DK05 only added the Turing loops, and DK05 -> DK06 only
 * appended fields at the very end of the kit (see DRUM_KIT_V5_SIZE), so
 * nothing in an older kit is lost by carrying it forward. See
 * kit_from_v3()/kit_from_v4()/read_kit().
 * Anything older than DK03 still reads as empty. */
#define DRUM_PRESET_MAGIC_V5	0x444B3035u	/* "DK05" -- DK06 minus the tail fields */
#define DRUM_PRESET_MAGIC_V4	0x444B3034u	/* "DK04" */
#define DRUM_PRESET_MAGIC_V3	0x444B3033u	/* "DK03" */

/* Autosave lives in sector 16 (WT_SECTOR_START), otherwise unused now
 * that wavetable capture/editing is gone. Unlike the 16 rotating slots
 * above, nothing else shares this sector, so it's erased and rewritten
 * whole rather than read-modify-written. */
#define DRUM_AUTOSAVE_SECTOR_ADDR	0x00010000u
#define DRUM_AUTOSAVE_DEBOUNCE_MS	2000u	/* "a short delay" after the last manual edit */

/* DK03 layout, kept only so kit_from_v3() can read it -- never written. */
typedef struct __attribute__((packed)) {
	uint8_t	voice_index;
	uint8_t	euclid_n;
	uint8_t	euclid_k;
	uint8_t	euclid_rotation;
	float	level;
	float	pitch;
	float	filter;
	float	decay;
	float	other;
	float	clock_divmult_id;
	uint8_t	density;
	uint8_t	humanize_q8;
	uint8_t	ghost_amount_q8;
	uint8_t	chaos_amount;
	uint8_t	filter_random_q8;
	uint8_t	decay_random_q8;
	uint8_t	other_random_q8;
	uint8_t	cv_mode;
} DrumChanPresetV3;

typedef struct __attribute__((packed)) {
	uint32_t			magic;
	DrumChanPresetV3	chan[NUM_CHANNELS];
	uint8_t				pattern_engine;
	uint8_t				grids_x;
	uint8_t				grids_y;
	uint8_t				grids_chaos;
	float				grids_clock_divmult_id;
} DrumKitPresetV3;

/* DK04 layout, kept only so kit_from_v4() can read it -- never written. */
typedef struct __attribute__((packed)) {
	uint8_t	voice_index;	/* 0xFF = silent channel (ops == NULL) */
	uint8_t	euclid_n;
	uint8_t	euclid_k;
	uint8_t	euclid_rotation;

	/* 0..1 params as 0..65535 (DK04 -- were full floats, repacked to
	 * make room for the step edits below in the 256B slot). */
	uint16_t	level_q16;
	uint16_t	filter_q16;
	uint16_t	decay_q16;
	uint16_t	other_q16;
	int16_t		pitch_cents;	/* semitones x100 */
	float		clock_divmult_id;
	uint8_t		density;		/* Grids-mode pattern density, unused by euclidean channels */

	/* Added in DK03. Quantized to a byte (0..255 standing for 0..1). */
	uint8_t	humanize_q8;
	uint8_t	ghost_amount_q8;
	uint8_t	chaos_amount;		/* already 0..255 natively, no requantization needed */
	uint8_t	filter_random_q8;
	uint8_t	decay_random_q8;
	uint8_t	other_random_q8;
	uint8_t	cv_mode;			/* 0..NUM_CV_MODES-1, fits a byte untouched */

	/* Added in DK04: manual step edits (see force_on/force_off in
	 * euclid_pattern.h). */
	uint32_t	force_on;
	uint32_t	force_off;
} DrumChanPresetV4;

typedef struct __attribute__((packed)) {
	uint32_t			magic;
	DrumChanPresetV4	chan[NUM_CHANNELS];
	uint8_t				pattern_engine;
	uint8_t				grids_x;
	uint8_t				grids_y;
	uint8_t				grids_chaos;
	float				grids_clock_divmult_id;
} DrumKitPresetV4;

typedef struct __attribute__((packed)) {
	uint8_t	voice_index;	/* 0xFF = silent channel (ops == NULL) */
	uint8_t	euclid_n;
	uint8_t	euclid_k;
	uint8_t	euclid_rotation;

	/* 0..1 params as 0..65535 (DK04 -- were full floats, repacked to
	 * make room for the step edits below in the 256B slot). */
	uint16_t	level_q16;
	uint16_t	filter_q16;
	uint16_t	decay_q16;
	uint16_t	other_q16;
	int16_t		pitch_cents;	/* semitones x100 */
	float		clock_divmult_id;
	uint8_t		density;		/* Grids-mode pattern density, unused by euclidean channels */

	/* Added in DK03. Quantized to a byte (0..255 standing for 0..1). */
	uint8_t	humanize_q8;
	uint8_t	ghost_amount_q8;
	uint8_t	chaos_amount;		/* already 0..255 natively, no requantization needed */
	uint8_t	filter_random_q8;
	uint8_t	decay_random_q8;
	uint8_t	other_random_q8;
	uint8_t	cv_mode;			/* 0..NUM_CV_MODES-1, fits a byte untouched */

	/* Added in DK04: manual step edits (see force_on/force_off in
	 * euclid_pattern.h). */
	uint32_t	force_on;
	uint32_t	force_off;

	/* Added in DK05: the Turing Machine loop (see tm_* in drum_ui.h). */
	uint8_t		tm_value[EUCLID_MAX_STEPS];
	uint8_t		tm_density;
	uint8_t		tm_change_q8;
	uint8_t		tm_seeded;
} DrumChanPreset;

/* 0..1 float <-> 0..255 byte, for the *_q8 fields above. */
static uint8_t q8_from_f(float v) { return (uint8_t)(_CLAMP_F(v, 0.0f, 1.0f) * 255.0f + 0.5f); }
static float   f_from_q8(uint8_t q) { return (float)q / 255.0f; }
static uint16_t q16_from_f(float v) { return (uint16_t)(_CLAMP_F(v, 0.0f, 1.0f) * 65535.0f + 0.5f); }
static float    f_from_q16(uint16_t q) { return (float)q / 65535.0f; }
static int16_t  cents_from_semis(float v)
{
	float c = _CLAMP_F(v, -327.0f, 327.0f) * 100.0f;
	return (int16_t)((c >= 0.0f) ? c + 0.5f : c - 0.5f);
}

typedef struct __attribute__((packed)) {
	uint32_t		magic;
	DrumChanPreset	chan[NUM_CHANNELS];

	/* Kit-wide pattern engine and, for Grids, its shared map position
	 * and chaos amount. */
	uint8_t			pattern_engine;
	uint8_t			grids_x;
	uint8_t			grids_y;
	uint8_t			grids_chaos;
	float			grids_clock_divmult_id;

	/* Added in DK06 -- appended here, after everything DK05 had, so a
	 * DK05 kit is exactly the first DRUM_KIT_V5_SIZE bytes of this one.
	 * Turing freedom per channel (see tm_freedom in drum_ui.h). */
	uint8_t			tm_freedom_q8[NUM_CHANNELS];
} DrumKitPreset;

#define DRUM_KIT_V5_SIZE	offsetof(DrumKitPreset, tm_freedom_q8)

_Static_assert(sizeof(DrumKitPreset) <= DRUM_PRESET_SLOT_SIZE,
               "DrumKitPreset no longer fits in one slot");
_Static_assert(sizeof(DrumKitPresetV4) <= DRUM_PRESET_LEGACY_SLOT_SIZE,
               "DrumKitPresetV4 must still fit the slot it was saved in");
_Static_assert(sizeof(DrumKitPresetV3) <= DRUM_PRESET_LEGACY_SLOT_SIZE,
               "DrumKitPresetV3 must still fit the slot it was saved in");

static uint8_t			selected_slot = 0;
static uint8_t			slot_filled[DRUM_PRESET_NUM_SLOTS];
static enum PressTypes	prev_press_level = RELEASED;

static uint32_t slot_addr(uint8_t slot)
{
	return DRUM_PRESET_SECTOR_ADDR + (uint32_t)slot * DRUM_PRESET_SLOT_SIZE;
}

static uint32_t legacy_slot_addr(uint8_t slot)
{
	return DRUM_PRESET_LEGACY_SECTOR_ADDR + (uint32_t)slot * DRUM_PRESET_LEGACY_SLOT_SIZE;
}

/* Shared by slot save/load and autosave below -- everything here is
 * "the whole kit" independent of *where* it ends up in flash. */
static void kit_from_live_state(DrumKitPreset *kit)
{
	memset(kit, 0, sizeof(*kit));
	kit->magic = DRUM_PRESET_MAGIC;

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		const o_drum_chan *d = &drum_chan[c];
		DrumChanPreset *p = &kit->chan[c];
		int8_t vi = drum_voice_registry_index(d->ops);

		p->voice_index      = (vi < 0) ? 0xFF : (uint8_t)vi;
		p->euclid_n         = (uint8_t)d->euclid.n;
		p->euclid_k         = (uint8_t)d->euclid.k;
		p->euclid_rotation  = (uint8_t)d->euclid.rotation;
		p->level_q16        = q16_from_f(d->level);
		p->pitch_cents      = cents_from_semis(d->pitch);
		p->filter_q16       = q16_from_f(d->filter);
		p->decay_q16        = q16_from_f(d->decay);
		p->other_q16        = q16_from_f(d->other);
		p->clock_divmult_id = d->clock_divmult_id;
		p->density          = d->density;

		p->humanize_q8       = q8_from_f(d->humanize);
		p->ghost_amount_q8   = q8_from_f(d->ghost_amount);
		p->chaos_amount      = d->chaos_amount;
		p->filter_random_q8  = q8_from_f(d->filter_random);
		p->decay_random_q8   = q8_from_f(d->decay_random);
		p->other_random_q8   = q8_from_f(d->other_random);
		p->cv_mode           = d->cv_mode;
		p->force_on          = d->euclid.force_on;
		p->force_off         = d->euclid.force_off;
		memcpy(p->tm_value, d->tm_value, sizeof(p->tm_value));
		p->tm_density        = d->tm_density;
		p->tm_change_q8      = q8_from_f(d->tm_change);
		p->tm_seeded         = d->tm_seeded;
		kit->tm_freedom_q8[c] = q8_from_f(d->tm_freedom);
	}

	kit->pattern_engine = (uint8_t)drum_pattern_engine;
	kit->grids_x        = grids_x;
	kit->grids_y        = grids_y;
	kit->grids_chaos    = pattern_chaos;
	kit->grids_clock_divmult_id = grids_clock_divmult_id;
}

/* Rebinds each channel's voice/pattern/params from a loaded kit. Runtime
 * DSP state (envelope phase, oscillator phase, ...) is never
 * serialized -- ops->init() plus a fresh push of filter/decay/other
 * gives every loaded voice a clean start rather than resuming
 * mid-envelope. */
static void kit_to_live_state(const DrumKitPreset *kit)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		o_drum_chan *d = &drum_chan[c];
		const DrumChanPreset *p = &kit->chan[c];

		d->ops = (p->voice_index == 0xFF) ? NULL : drum_voice_registry_lookup(p->voice_index);
		/* Same guard init_drum_ui()/the LFOSHAPE voice-cycle path both
		 * have and this was missing: refuse to bind a voice whose state
		 * doesn't fit DRUM_VOICE_STATE_BYTES rather than letting
		 * ops->init() below write past the end of d->state and corrupt
		 * whatever's next in drum_chan[] (the following channel's own
		 * `ops` pointer, first). None of today's registry entries
		 * actually exceed the budget, but a corrupt/stale flash record
		 * has no other bounds check on voice_index's *size*, only its
		 * range (drum_voice_registry_lookup() already clamps that). */
		if (d->ops && d->ops->state_size > DRUM_VOICE_STATE_BYTES)
			d->ops = NULL;

		/* n/k/rotation/pattern are read from OSC_TIM -- hold it off
		 * while rewriting them as a group, same idiom as drum_ui.c's
		 * own pattern-encoder handling. */
		__disable_irq();
		euclid_set_n(&d->euclid, p->euclid_n);
		euclid_set_k(&d->euclid, p->euclid_k);
		euclid_set_rotation(&d->euclid, p->euclid_rotation);
		d->euclid.force_on  = p->force_on  & ~p->force_off;
		d->euclid.force_off = p->force_off;
		__enable_irq();

		d->level            = f_from_q16(p->level_q16);
		d->pitch            = (float)p->pitch_cents / 100.0f;
		d->filter           = f_from_q16(p->filter_q16);
		d->decay            = f_from_q16(p->decay_q16);
		d->other            = f_from_q16(p->other_q16);
		d->clock_divmult_id = p->clock_divmult_id;
		d->clock_rate       = calc_divmult_amount(d->clock_divmult_id);
		d->density          = p->density;

		d->humanize      = f_from_q8(p->humanize_q8);
		d->ghost_amount  = f_from_q8(p->ghost_amount_q8);
		d->chaos_amount  = p->chaos_amount;
		d->filter_random = f_from_q8(p->filter_random_q8);
		d->decay_random  = f_from_q8(p->decay_random_q8);
		d->other_random  = f_from_q8(p->other_random_q8);
		d->filter_offset = 0.0f;
		d->decay_offset  = 0.0f;
		d->other_offset  = 0.0f;
		d->cv_mode       = p->cv_mode;

		__disable_irq();
		memcpy(d->tm_value, p->tm_value, sizeof(d->tm_value));
		d->tm_density    = p->tm_density;
		d->tm_change     = f_from_q8(p->tm_change_q8);
		d->tm_seeded     = p->tm_seeded;
		d->tm_freedom    = f_from_q8(kit->tm_freedom_q8[c]);
		__enable_irq();

		if (d->ops) {
			d->ops->init(d->state);
			d->ops->set_filter(d->state, d->filter);
			d->ops->set_decay(d->state, d->decay);
			d->ops->set_other(d->state, d->other);
		}
	}

	drum_pattern_engine = (kit->pattern_engine == PATTERN_ENGINE_GRIDS)  ? PATTERN_ENGINE_GRIDS
	                    : (kit->pattern_engine == PATTERN_ENGINE_TURING) ? PATTERN_ENGINE_TURING
	                    : PATTERN_ENGINE_EUCLIDEAN;
	if (drum_pattern_engine == PATTERN_ENGINE_TURING)
		drum_ui_tm_seed_unseeded();
	grids_x     = kit->grids_x;
	grids_y     = kit->grids_y;
	pattern_chaos = kit->grids_chaos;
	grids_clock_divmult_id = kit->grids_clock_divmult_id;
	grids_clock_rate       = calc_divmult_amount(grids_clock_divmult_id);

	/* Without this, the very next read_channel_sliders() call would
	 * instantly overwrite every channel's just-loaded k/density with
	 * whatever its physical slider happens to be sitting at -- see the
	 * comment on drum_ui_request_slider_pickup() for the full story. */
	drum_ui_request_slider_pickup();
	drum_ui_request_pattern_realign();
}

/* Tail fields added after DK05, at their defaults -- for every kit
 * converted from an older layout. */
static void kit_default_tail(DrumKitPreset *kit)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++)
		kit->tm_freedom_q8[c] = q8_from_f(0.5f);
}

/* DK03 -> DK04: same fields, repacked, with no step edits. */
static void kit_from_v3(DrumKitPreset *kit, const DrumKitPresetV3 *v3)
{
	memset(kit, 0, sizeof(*kit));
	kit->magic = DRUM_PRESET_MAGIC;
	kit_default_tail(kit);

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		const DrumChanPresetV3 *o = &v3->chan[c];
		DrumChanPreset *p = &kit->chan[c];

		p->voice_index      = o->voice_index;
		p->euclid_n         = o->euclid_n;
		p->euclid_k         = o->euclid_k;
		p->euclid_rotation  = o->euclid_rotation;
		p->level_q16        = q16_from_f(o->level);
		p->pitch_cents      = cents_from_semis(o->pitch);
		p->filter_q16       = q16_from_f(o->filter);
		p->decay_q16        = q16_from_f(o->decay);
		p->other_q16        = q16_from_f(o->other);
		p->clock_divmult_id = o->clock_divmult_id;
		p->density          = o->density;
		p->humanize_q8      = o->humanize_q8;
		p->ghost_amount_q8  = o->ghost_amount_q8;
		p->chaos_amount     = o->chaos_amount;
		p->filter_random_q8 = o->filter_random_q8;
		p->decay_random_q8  = o->decay_random_q8;
		p->other_random_q8  = o->other_random_q8;
		p->cv_mode          = o->cv_mode;
	}

	kit->pattern_engine         = v3->pattern_engine;
	kit->grids_x                = v3->grids_x;
	kit->grids_y                = v3->grids_y;
	kit->grids_chaos            = v3->grids_chaos;
	kit->grids_clock_divmult_id = v3->grids_clock_divmult_id;
}

/* DK04 -> DK05: every field carries over; the Turing loops start out
 * unseeded, so they're seeded from the kit's euclidean patterns the
 * first time Turing mode is entered. */
static void kit_from_v4(DrumKitPreset *kit, const DrumKitPresetV4 *v4)
{
	memset(kit, 0, sizeof(*kit));
	kit->magic = DRUM_PRESET_MAGIC;
	kit_default_tail(kit);

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		const DrumChanPresetV4 *o = &v4->chan[c];
		DrumChanPreset *p = &kit->chan[c];

		p->voice_index      = o->voice_index;
		p->euclid_n         = o->euclid_n;
		p->euclid_k         = o->euclid_k;
		p->euclid_rotation  = o->euclid_rotation;
		p->level_q16        = o->level_q16;
		p->filter_q16       = o->filter_q16;
		p->decay_q16        = o->decay_q16;
		p->other_q16        = o->other_q16;
		p->pitch_cents      = o->pitch_cents;
		p->clock_divmult_id = o->clock_divmult_id;
		p->density          = o->density;
		p->humanize_q8      = o->humanize_q8;
		p->ghost_amount_q8  = o->ghost_amount_q8;
		p->chaos_amount     = o->chaos_amount;
		p->filter_random_q8 = o->filter_random_q8;
		p->decay_random_q8  = o->decay_random_q8;
		p->other_random_q8  = o->other_random_q8;
		p->cv_mode          = o->cv_mode;
		p->force_on         = o->force_on;
		p->force_off        = o->force_off;
	}

	kit->pattern_engine         = v4->pattern_engine;
	kit->grids_x                = v4->grids_x;
	kit->grids_y                = v4->grids_y;
	kit->grids_chaos            = v4->grids_chaos;
	kit->grids_clock_divmult_id = v4->grids_clock_divmult_id;
}

/* Reads a kit into `kit` (always the current layout): a current-layout
 * kit at `addr`, or failing that an older (DK04/DK03) one at
 * `legacy_addr`, converted. The autosave passes the same address for
 * both (it never moved). 0 if nothing usable is stored. */
static uint8_t read_kit(uint32_t addr, uint32_t legacy_addr, DrumKitPreset *kit)
{
	static DrumKitPreset cur;
	union {
		DrumKitPresetV4	v4;
		DrumKitPresetV3	v3;
	} old;

	sFLASH_read_buffer((uint8_t *)&cur, addr, sizeof(cur));
	if (cur.magic == DRUM_PRESET_MAGIC) {
		*kit = cur;
		return 1;
	}
	if (cur.magic == DRUM_PRESET_MAGIC_V5) {
		/* Same layout up to the DK06 tail -- whatever follows it in
		 * flash is not DK06 data, so the tail takes its defaults. */
		memcpy(kit, &cur, DRUM_KIT_V5_SIZE);
		kit->magic = DRUM_PRESET_MAGIC;
		kit_default_tail(kit);
		return 1;
	}

	sFLASH_read_buffer((uint8_t *)&old, legacy_addr, sizeof(old));
	if (old.v4.magic == DRUM_PRESET_MAGIC_V4) {
		kit_from_v4(kit, &old.v4);
		return 1;
	}
	if (old.v3.magic == DRUM_PRESET_MAGIC_V3) {
		kit_from_v3(kit, &old.v3);
		return 1;
	}
	return 0;
}

static void save_slot(uint8_t slot)
{
	/* A single slot write shares a sector with 15 others, so saving
	 * has to read-modify-write all 16 slots rather than erasing just
	 * this one -- the flash chip only erases at sector granularity. The
	 * rest of the 64kB sector is unused, so only the slot area itself
	 * is carried over. In SRAM1 (8kB is a lot of DTCM for this). */
	static SRAM1DATA uint8_t area_buf[DRUM_PRESET_AREA_SIZE];
	DrumKitPreset kit;

	kit_from_live_state(&kit);

	/* Slots never re-saved since DK05 still hold their only copy in
	 * the legacy area: carry each over converted, so erasing this
	 * sector can't lose one (the legacy area itself is never erased
	 * here either way). */
	sFLASH_read_buffer(area_buf, DRUM_PRESET_SECTOR_ADDR, sizeof(area_buf));
	for (uint8_t s = 0; s < DRUM_PRESET_NUM_SLOTS; s++) {
		DrumKitPreset *k = (DrumKitPreset *)(area_buf + (uint32_t)s * DRUM_PRESET_SLOT_SIZE);
		if (s == slot) {
			memcpy(k, &kit, sizeof(kit));
		} else if (k->magic != DRUM_PRESET_MAGIC) {
			DrumKitPreset conv;
			if (read_kit(slot_addr(s), legacy_slot_addr(s), &conv))
				memcpy(k, &conv, sizeof(conv));
		}
	}
	sFLASH_erase_sector(DRUM_PRESET_SECTOR_ADDR);
	sFLASH_write_buffer(area_buf, DRUM_PRESET_SECTOR_ADDR, sizeof(area_buf));

	slot_filled[slot] = 1;
}

static uint8_t load_slot(uint8_t slot)
{
	DrumKitPreset kit;

	if (!read_kit(slot_addr(slot), legacy_slot_addr(slot), &kit))
		return 0;

	kit_to_live_state(&kit);
	return 1;
}

static void save_autosave(void)
{
	DrumKitPreset kit;

	kit_from_live_state(&kit);
	sFLASH_erase_sector(DRUM_AUTOSAVE_SECTOR_ADDR);
	sFLASH_write_buffer((uint8_t *)&kit, DRUM_AUTOSAVE_SECTOR_ADDR, sizeof(kit));
}

static uint8_t load_autosave(void)
{
	DrumKitPreset kit;

	if (!read_kit(DRUM_AUTOSAVE_SECTOR_ADDR, DRUM_AUTOSAVE_SECTOR_ADDR, &kit))
		return 0;

	kit_to_live_state(&kit);
	return 1;
}

/* Debounced dirty-tracking for the autosave above: rather than
 * instrumenting every single call site that can change drum_chan[]/
 * grids_x/y/chaos/engine (sliders, encoders, preset loads, ...), just
 * compare a fresh snapshot against the last-seen one each tick -- cheap
 * relative to the ~100ms+ flash erase it's guarding, and every field it
 * covers is already quantized/hysteretic at its source (see
 * read_channel_sliders()), so it settles to a stable snapshot rather
 * than chattering on ADC noise. */
static DrumKitPreset	autosave_last_seen;
static uint8_t			autosave_dirty = 0;
static uint32_t			autosave_last_change_ms = 0;

/* The live snapshot for dirty-tracking, minus the Turing loop values:
 * with any change amount dialled in they mutate every pass, so
 * comparing them would keep the snapshot from ever settling and the
 * autosave would never fire at all. They're still written with every
 * autosave; they just don't trigger one (locking a loop does -- turning
 * the change amount to 0 is itself a change). */
static void autosave_snapshot(DrumKitPreset *kit)
{
	kit_from_live_state(kit);
	for (uint8_t c = 0; c < NUM_CHANNELS; c++)
		memset(kit->chan[c].tm_value, 0, sizeof(kit->chan[c].tm_value));
}

void update_drum_autosave(void)
{
	DrumKitPreset now_kit;
	uint32_t now_ms = HAL_GetTick() / TICKS_PER_MS;

	autosave_snapshot(&now_kit);
	if (memcmp(&now_kit, &autosave_last_seen, sizeof(now_kit)) != 0) {
		autosave_last_seen = now_kit;
		autosave_last_change_ms = now_ms;
		autosave_dirty = 1;
		return;
	}

	if (autosave_dirty && (now_ms - autosave_last_change_ms) >= DRUM_AUTOSAVE_DEBOUNCE_MS) {
		save_autosave();
		autosave_dirty = 0;
	}
}

void init_drum_preset(void)
{
	for (uint8_t s = 0; s < DRUM_PRESET_NUM_SLOTS; s++) {
		uint32_t magic = 0, legacy = 0;
		sFLASH_read_buffer((uint8_t *)&magic, slot_addr(s), sizeof(magic));
		sFLASH_read_buffer((uint8_t *)&legacy, legacy_slot_addr(s), sizeof(legacy));
		slot_filled[s] = (magic == DRUM_PRESET_MAGIC) || (magic == DRUM_PRESET_MAGIC_V5)
		              || (legacy == DRUM_PRESET_MAGIC_V4) || (legacy == DRUM_PRESET_MAGIC_V3);
	}
	prev_press_level = rotary_pressed(rotm_PRESET);

	/* Restore whatever was live when the module was last powered off,
	 * independent of the 16 numbered slots above. If there's no
	 * autosave yet (first boot), leave init_drum_ui()'s hard defaults
	 * in place. Either way, seed the dirty-tracking snapshot to match
	 * so update_drum_autosave() doesn't immediately re-save on the
	 * very next tick. */
	load_autosave();
	autosave_snapshot(&autosave_last_seen);
	autosave_dirty = 0;
}

void read_drum_preset_ui(void)
{
	int16_t enc = pop_encoder_q(pec_LOADPRESET);
	if (enc) {
		selected_slot = (uint8_t)_WRAP_I16((int16_t)selected_slot + enc, 0, DRUM_PRESET_NUM_SLOTS - 1);
		start_ongoing_display_drum_preset(DRUM_PRESET_DISP_BROWSE);
	}

	/* rotary_pressed() reports how long the press has *currently*
	 * lasted, not a discrete tap classification, so the load/save
	 * decision is made on the release edge by looking at whichever
	 * level the press had reached right before it. */
	enum PressTypes level = rotary_pressed(rotm_PRESET);
	if (level == RELEASED && prev_press_level != RELEASED) {
		if (prev_press_level == LONG_PRESSED) {
			save_slot(selected_slot);
			start_ongoing_display_drum_preset(DRUM_PRESET_DISP_SAVED);
		} else if (load_slot(selected_slot)) {
			start_ongoing_display_drum_preset(DRUM_PRESET_DISP_LOADED);
		}
	}
	prev_press_level = level;
}

uint8_t drum_preset_selected_slot(void) { return selected_slot; }

uint8_t drum_preset_slot_filled(uint8_t slot)
{
	return (slot < DRUM_PRESET_NUM_SLOTS) ? slot_filled[slot] : 0;
}
