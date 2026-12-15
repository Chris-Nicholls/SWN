/*
 * test_main.cpp — perceptual loudness survey over every voice in
 * kDrumVoiceRegistry. Renders each at a fixed neutral setting (filter
 * wide open, decay/other at a middling default, pitch 0) and reports:
 *
 *   - peak sample amplitude (what the earlier per-family harnesses
 *     already measured -- confirms no engine is clipping or silent)
 *   - K-weighted integrated loudness (ITU-R BS.1770's perceptual
 *     pre-filter: a high-shelf around 2-4kHz plus a bass rolloff below
 *     ~100Hz, which is the standard model for "how loud does this
 *     actually sound" as opposed to raw sample amplitude)
 *
 * The K-weighted number is what gain_table.py normalises against to
 * produce each voice's mix_trim correction -- peak/RMS alone can't see
 * the effect a kick's 60Hz fundamental or a cymbal's 3kHz shimmer has
 * on perceived loudness; K-weighting is built to see exactly that.
 *
 * Usage:
 *   ./loudness_survey [out_dir]
 * Writes out/<voice_name>.wav for every registry entry and out/survey.csv
 * (index,name,category,engine,peak,rms_dbfs,k_lufs).
 */
extern "C" {
#include "drum_voice.h"
}

#include "wav_io.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

constexpr int kBlockSize = 64;
constexpr float kSR = DRUM_VOICE_SAMPLE_RATE;

/* ITU-R BS.1770-4 K-weighting, standard published biquad coefficients
 * for 48kHz: stage 1 is a high-shelf (head diffraction model, +4dB
 * above ~1.5kHz), stage 2 is a highpass (~38Hz -- discards sub-bass
 * that barely registers as loudness). Two cascaded biquads, Direct
 * Form I. */
struct Biquad {
	double b0, b1, b2, a1, a2;
	double x1 = 0, x2 = 0, y1 = 0, y2 = 0;

	float process(float in)
	{
		double x0 = in;
		double y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
		x2 = x1; x1 = x0;
		y2 = y1; y1 = y0;
		return (float)y0;
	}
};

Biquad stage1() { return { 1.53512485958697, -2.69169618940638, 1.19839281085285,
                           -1.69065929318241, 0.73248077421585 }; }
Biquad stage2() { return { 1.0, -2.0, 1.0, -1.99004745483398, 0.99007225036621 }; }

struct Scenario {
	float pitch, filter01, decay01, other01;
};

/* One fixed, neutral setting for every voice -- this survey is about
 * comparing voices to each other, not sweeping each one's own knobs
 * (the per-family harnesses already do that). Matches roughly what
 * each family's own "_default" scenario uses. A voice with its own
 * registry defaults is measured there instead, since that is where it
 * starts on the module. */
const Scenario kNeutral = { 0.0f, 1.0f, 0.5f, 0.3f };

void render_voice(const DrumVoiceOps &ops, const DrumVoiceDefaults *def, float duration_s, std::vector<float> &out)
{
	std::vector<unsigned char> state(ops.state_size);
	void *st = state.data();

	ops.init(st);
	ops.set_filter(st, def ? def->filter : kNeutral.filter01);
	ops.set_decay(st, def ? def->decay : kNeutral.decay01);
	ops.set_other(st, def ? def->other : kNeutral.other01);
	ops.trigger(st, kNeutral.pitch);

	int n_total = (int)(duration_s * kSR);
	out.assign(n_total, 0.0f);

	for (int i = 0; i < n_total; i += kBlockSize) {
		int n = std::min(kBlockSize, n_total - i);
		ops.render(st, out.data() + i, n);
	}
}

float peak_abs(const std::vector<float> &y)
{
	float m = 0.0f;
	for (float v : y) m = std::max(m, std::fabs(v));
	return m;
}

/* First..last sample index where |y| exceeds 1% of the hit's own peak --
 * the window a listener actually hears as "the hit", independent of how
 * much trailing silence padding the fixed render duration adds. Measuring
 * loudness over that window (rather than the whole buffer) keeps a short
 * tight hat and a long ringing cymbal comparable on the same terms. */
std::pair<int,int> audible_range(const std::vector<float> &y)
{
	float thresh = 0.01f * peak_abs(y);
	int first = -1, last = 0;
	for (int i = 0; i < (int)y.size(); i++) {
		if (std::fabs(y[i]) > thresh) {
			if (first < 0) first = i;
			last = i;
		}
	}
	if (first < 0) return {0, 0};
	return {first, last + 1};
}

/* K-weighted integrated loudness in LUFS (ITU-R BS.1770, mono/ungated --
 * this survey isn't measuring broadcast program loudness, just wants a
 * consistent perceptual yardstick to compare drum hits to each other). */
float k_weighted_lufs(const std::vector<float> &y, int start, int end)
{
	Biquad s1 = stage1(), s2 = stage2();
	double acc = 0.0;
	int n = 0;
	for (int i = start; i < end; i++) {
		float v = s2.process(s1.process(y[i]));
		acc += (double)v * v;
		n++;
	}
	if (n == 0) return -120.0f;
	double mean_sq = acc / n;
	if (mean_sq <= 1e-12) return -120.0f;
	return (float)(-0.691 + 10.0 * std::log10(mean_sq));
}

float rms_dbfs(const std::vector<float> &y, int start, int end)
{
	double acc = 0.0;
	int n = 0;
	for (int i = start; i < end; i++) { acc += (double)y[i] * y[i]; n++; }
	if (n == 0 || acc <= 0.0) return -120.0f;
	return (float)(10.0 * std::log10(acc / n));
}

} /* namespace */

int main(int argc, char **argv)
{
	std::string out_dir = (argc > 1) ? argv[1] : "out";

	static const char *kCatNames[] = { "kick", "snare", "chat", "ohat", "other" };
	static const char *kEngNames[] = { "mpump", "deluge", "chip", "roller",
	                                    "plaits", "phisem", "capture", "fm", "ride", "hat" };

	printf("%-24s %-6s %-8s  %7s  %9s  %9s  %8s  %13s\n",
	       "voice", "cat", "engine", "peak", "rms_dbfs", "k_lufs", "mix_trim", "trimmed_k_lufs");

	FILE *csv = fopen((out_dir + "/survey.csv").c_str(), "w");
	fprintf(csv, "index,name,category,engine,peak,rms_dbfs,k_lufs,mix_trim,trimmed_k_lufs\n");

	for (uint8_t i = 0; i < kNumDrumVoices; i++) {
		const DrumVoiceEntry &e = kDrumVoiceRegistry[i];

		/* Long enough for the slowest ringing cymbal/open-hat voices to
		 * decay into the 1%-of-peak floor audible_range() looks for. */
		std::vector<float> y;
		render_voice(*e.ops, e.defaults, 6.0f, y);

		auto [start, end] = audible_range(y);
		float pk = peak_abs(y);
		float rdb = rms_dbfs(y, start, end);
		float klu = k_weighted_lufs(y, start, end);

		/* Sanity check on the mix_trim column already baked into the
		 * registry (src/drum_voice.c) -- applying it here should pull
		 * every non-clamped voice to the same trimmed_k_lufs, confirming
		 * the pasted table matches what gain_table.py computed. */
		std::vector<float> yt(y.size());
		for (size_t j = 0; j < y.size(); j++) yt[j] = y[j] * e.mix_trim;
		float tklu = k_weighted_lufs(yt, start, end);

		printf("%-24s %-6s %-8s  %7.3f  %9.2f  %9.2f  %8.3f  %13.2f\n",
		       e.name, kCatNames[e.category], kEngNames[e.engine], pk, rdb, klu, e.mix_trim, tklu);
		fprintf(csv, "%u,%s,%s,%s,%.4f,%.2f,%.2f,%.3f,%.2f\n",
		        i, e.name, kCatNames[e.category], kEngNames[e.engine], pk, rdb, klu, e.mix_trim, tklu);

		std::string wav_name = out_dir + "/" + std::to_string(i) + "_" + e.name + ".wav";
		for (char &c : wav_name) if (c == ' ') c = '_';
		wav::write_mono_f32(wav_name, y, (uint32_t)kSR);
	}

	fclose(csv);
	printf("\n%d voices surveyed. WAVs + survey.csv written under %s/\n",
	       (int)kNumDrumVoices, out_dir.c_str());
	return 0;
}
