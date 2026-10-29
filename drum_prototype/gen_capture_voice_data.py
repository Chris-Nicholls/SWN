"""
One-shot data-freezing pass for the DRUM_ENGINE_CAPTURE port (see
inc/drum_capture_data/*.h). Pulls the exact same extraction/fit calls
render_wavetable_drums.py's capture_* functions already make, and writes
their outputs as C const-array headers -- this script is NOT part of the
firmware build, it's a one-time generator whose output gets checked in.

Run once from this directory:  python3 gen_capture_voice_data.py
"""
import os

import numpy as np

import render_wavetable_drums as R

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "inc", "drum_capture_data")


def to_int16_tables(tables):
    """Peak-normalise across ALL frames together (preserves relative
    amplitude between frames, same as how the existing inc/spheres/*.h
    wavetable data is full-scale int16) and quantise."""
    stacked = np.stack(tables)
    peak = np.max(np.abs(stacked)) + 1e-12
    scaled = stacked / peak * 32767.0 * 0.98
    return np.clip(np.round(scaled), -32768, 32767).astype(np.int16)


def write_table_header(path, guard, array_name, int16_tables, extra_lines=None):
    n_frames, table_len = int16_tables.shape
    with open(path, "w") as f:
        f.write("#pragma once\n\n")
        f.write("#include <stdint.h>\n\n")
        f.write(f"#define {guard}_N_FRAMES {n_frames}\n")
        f.write(f"#define {guard}_TABLE_LEN {table_len}\n\n")
        if extra_lines:
            for line in extra_lines:
                f.write(line + "\n")
            f.write("\n")
        f.write(f"static const int16_t {array_name}[{guard}_N_FRAMES][{guard}_TABLE_LEN] = {{\n")
        for row in int16_tables:
            f.write("\t{ " + ",".join(str(int(v)) for v in row) + " },\n")
        f.write("};\n")
    print("wrote", path, int16_tables.shape)


def gen_crash():
    path = f"{R.MIC_KIT_DIR}/DelugeMicKit_Crash.wav"
    tables = R.extract_capture_frames(path, n_frames=16, trim_seconds=0.15, table_fade=48)
    int16_tables = to_int16_tables(tables)
    extra = ["/* freq=150.0f (see capture_crash_hybrid); band_fits/modes below are",
             " * the hand-verified CRASH_BAND_FITS/CRASH_MODES from",
             " * render_wavetable_drums.py, copied verbatim. */"]
    write_table_header(
        os.path.join(OUT_DIR, "capture_crash.h"), "CAPTURE_CRASH", "kCaptureCrashTables",
        int16_tables, extra,
    )
    emit_band_fits_modes("capture_crash.h", "CAPTURE_CRASH", R.CRASH_BAND_FITS, R.CRASH_MODES)


def gen_crash_shiny():
    path = f"{R.ACOUSTIC_DIR}/Cymbals/Cymbals/OS_SC_Crash_Shiny.wav"
    tables = R.extract_capture_frames(path, n_frames=16, trim_seconds=0.12, table_fade=48)
    int16_tables = to_int16_tables(tables)
    extra = ["/* freq=150.0f (see capture_crash_shiny_hybrid); band_fits/modes",
             " * below were computed once via fit_band_decays()/find_resonant_modes()",
             " * against OS_SC_Crash_Shiny.wav and frozen here. */"]
    write_table_header(
        os.path.join(OUT_DIR, "capture_crash_shiny.h"), "CAPTURE_CRASH_SHINY",
        "kCaptureCrashShinyTables", int16_tables, extra,
    )
    band_fits = R.fit_band_decays(path, R.STANDARD_BANDS)
    modes = R.find_resonant_modes(path, tail_start_sec=0.25, n_modes=4)
    emit_band_fits_modes("capture_crash_shiny.h", "CAPTURE_CRASH_SHINY", band_fits, modes)


def emit_band_fits_modes(filename, guard, band_fits, modes):
    path = os.path.join(OUT_DIR, filename)
    with open(path, "a") as f:
        f.write(f"\n#define {guard}_NUM_BANDS {len(band_fits)}\n")
        f.write(f"typedef struct {{ float lo_hz, hi_hz, level_db0, rate_db_per_sec; }} {guard}_Band;\n")
        f.write(f"static const {guard}_Band k{guard.title().replace('_','')}Bands[{guard}_NUM_BANDS] = {{\n")
        for lo, hi, lvl, rate in band_fits:
            f.write(f"\t{{ {lo:.1f}f, {hi:.1f}f, {lvl:.4f}f, {rate:.4f}f }},\n")
        f.write("};\n\n")

        f.write(f"#define {guard}_NUM_MODES {len(modes)}\n")
        f.write(f"typedef struct {{ float freq_hz, prominence_db; }} {guard}_Mode;\n")
        f.write(f"static const {guard}_Mode k{guard.title().replace('_','')}Modes[{guard}_NUM_MODES] = {{\n")
        for freq, prom in modes:
            f.write(f"\t{{ {freq:.2f}f, {prom:.3f}f }},\n")
        f.write("};\n")
    print("appended band/mode constants to", path)


def gen_kick(name, path, total_duration, click_decay_ms):
    settled_hz = R.measure_settled_pitch(path, 0.35, 0.75)  # settled_frac default in capture_kick_pitch_envelope
    texture_tables_all = R.extract_capture_frames(path, n_frames=24, trim_seconds=None, table_fade=48)
    lo, hi = 0, max(2, int(0.35 * 24))
    texture_tables = texture_tables_all[lo:hi]
    int16_tables = to_int16_tables(texture_tables)
    guard = f"CAPTURE_{name.upper()}"
    extra = [
        f"#define {guard}_SETTLED_HZ {settled_hz:.4f}f",
        f"#define {guard}_TOTAL_DURATION_S {total_duration:.4f}f",
        f"#define {guard}_CLICK_DECAY_MS {click_decay_ms:.4f}f",
        "/* sweep_ratio=3.0, sweep_ms=35, decay_floor=0.001, sub_mix=1.3,",
        " * sub_hp_cutoff=110 -- capture_kick_pitch_envelope()'s own defaults,",
        " * ported as literals directly in the voice .c file. */",
    ]
    write_table_header(
        os.path.join(OUT_DIR, f"capture_{name}.h"), guard, f"kCapture{name.title().replace('_','')}Tables",
        int16_tables, extra,
    )


def gen_snare(name, path, total_duration):
    tables = R.extract_capture_frames(path, n_frames=10, trim_seconds=None, table_fade=32)
    int16_tables = to_int16_tables(tables)
    guard = f"CAPTURE_{name.upper()}"
    extra = [
        f"#define {guard}_TOTAL_DURATION_S {total_duration:.4f}f",
        "/* freq = 44100.0f/512.0f (NATURAL_FREQ, source-rate-derived --",
        " * see the drum_capture_dsp.h header comment on why this is NOT",
        " * recomputed against the firmware's 48kHz render rate). */",
    ]
    write_table_header(
        os.path.join(OUT_DIR, f"capture_{name}.h"), guard, f"kCapture{name.title().replace('_','')}Tables",
        int16_tables, extra,
    )


if __name__ == "__main__":
    os.makedirs(OUT_DIR, exist_ok=True)
    gen_crash()
    gen_crash_shiny()
    gen_kick("kick_beef", f"{R.ACOUSTIC_DIR}/Kicks/OS_SC_Kick_Beef.wav", 0.7, 70)
    gen_kick("kick_live", f"{R.ACOUSTIC_DIR}/Kicks/OS_SC_Kick_Live.wav", 0.65, 70)
    gen_snare("snare_real", f"{R.ACOUSTIC_DIR}/Snares/OS_SC_Snare_Real.wav", 0.19)
    gen_snare("snare_roomy", f"{R.ACOUSTIC_DIR}/Snares/OS_SC_Snare_Roomy.wav", 0.19)
    print("done")
