#!/usr/bin/env python3
"""
Turns out/survey.csv (from ./loudness_survey, K-weighted LUFS per voice)
into a per-voice mix_trim gain table to paste into kDrumVoiceRegistry in
src/drum_voice.c.

Target loudness is the MEDIAN k_lufs across the whole registry -- robust
to the chip family (naturally ~10dB hotter, buzzy NES-APU character) and
the capture family (naturally ~7dB quieter, deliberately subtle ambient
recordings) dragging a mean off-center.

Per-voice correction is clamped to +-8dB (0.4x-2.5x) rather than forcing
every voice to identical loudness: the goal is to fix cross-category
imbalance a listener actually notices when a kit is playing (kick buried,
ride/fm-ring blaring), not to erase each family's own character by
dragging quiet ambient recordings up 15-20dB into noise/artifact
territory or squashing the chip family's intentionally hot, aggressive
sound down to match a mellow capture voice.

Usage:
    ./loudness_survey out   # writes out/survey.csv
    python3 gain_table.py out/survey.csv
"""
import csv
import sys
import math

CLAMP_DB = 8.0

def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "out/survey.csv"
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        r["k_lufs"] = float(r["k_lufs"])
        r["peak"] = float(r["peak"])

    lufs_sorted = sorted(r["k_lufs"] for r in rows)
    n = len(lufs_sorted)
    target = (lufs_sorted[n // 2] if n % 2 else
              0.5 * (lufs_sorted[n // 2 - 1] + lufs_sorted[n // 2]))

    print(f"# {n} voices, target (median k_lufs) = {target:.2f} LUFS, clamp +-{CLAMP_DB}dB\n")
    print(f"{'voice':<24} {'k_lufs':>8} {'raw_dB':>8} {'trim_dB':>8} {'trim_gain':>10} {'peak*trim':>10}")

    trims = []
    for r in rows:
        raw_db = target - r["k_lufs"]
        clamped_db = max(-CLAMP_DB, min(CLAMP_DB, raw_db))
        gain = 10 ** (clamped_db / 20.0)
        new_peak = r["peak"] * gain
        flag = "  ! new peak > 1.0, will lean on the limiter" if new_peak > 1.0 else ""
        print(f"{r['name']:<24} {r['k_lufs']:>8.2f} {raw_db:>8.2f} {clamped_db:>8.2f} "
              f"{gain:>10.4f} {new_peak:>10.3f}{flag}")
        trims.append((int(r["index"]), r["name"], gain))

    print("\n// mix_trim column, in kDrumVoiceRegistry order (paste into src/drum_voice.c):")
    for idx, name, gain in trims:
        print(f"\t{gain:.3f}f,  // [{idx}] {name}")

if __name__ == "__main__":
    main()
