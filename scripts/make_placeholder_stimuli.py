#!/usr/bin/env python3
"""Generate the PLACEHOLDER_*.wav beeps that stand in for the real recorded messages.

These are NOT stimuli. They are sine beeps of plausible length so the pipeline (pass controller,
audio player, session runner, sync) can run before the team has recorded the real messages.
Every file is named PLACEHOLDER_*.wav and every manifest entry using them is flagged as a
placeholder; ``scripts/stimuli_check.py --strict`` refuses them for the real study.

Output (mono, 16-bit PCM, 48 kHz by default; deterministic, so re-running gives identical bytes):

    PLACEHOLDER_P.wav           1.40 s, 440 Hz  (used by P_R and P_L: identical text)
    PLACEHOLDER_I_R.wav         1.35 s, 554 Hz
    PLACEHOLDER_I_L.wav         1.30 s, 622 Hz
    PLACEHOLDER_A_R.wav         1.55 s, 698 Hz
    PLACEHOLDER_A_L.wav         1.60 s, 784 Hz
    PLACEHOLDER_chime.wav       0.40 s, decaying 1047 + 1568 Hz bell
    PLACEHOLDER_sync_chime.wav  0.30 s, sharp-onset 2000 + 3000 Hz burst

Each message beep starts after 20 ms of silence, is amplitude-modulated at 4 Hz (syllable-like)
and ends exactly at the placeholder ``word_end_s`` of ``stimuli/manifest.yaml``; the rest of the
file is silence. All message beeps have the same peak and the same RMS.

Usage:
    python scripts/make_placeholder_stimuli.py                  # write into stimuli/ (no overwrite)
    python scripts/make_placeholder_stimuli.py --force          # overwrite existing placeholders
    python scripts/make_placeholder_stimuli.py --out-dir /tmp/x --rate 44100
    python scripts/make_placeholder_stimuli.py --list           # print the table, write nothing

Needs numpy and the stdlib ``wave`` module only (Python 3.8 / numpy 1.17 compatible).
"""
from __future__ import annotations

import argparse
import os
import sys
import wave

import numpy as np

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DEFAULT_OUT = os.path.join(REPO_ROOT, "stimuli")

LEAD_S = 0.020          # silence before each beep (s)
RAMP_S = 0.010          # raised-cosine fade in / out of message beeps (s)
MESSAGE_PEAK = 0.5      # linear peak of message beeps (-6 dBFS)
CHIME_PEAK = 0.5
SYNC_PEAK = 0.7

# name -> (duration_s, tone_end_s (= placeholder word_end_s), frequency_hz)
# tone_end_s must match word_end_s in stimuli/manifest.yaml (tests/test_stimuli.py checks it).
MESSAGES = [
    ("PLACEHOLDER_P.wav", 1.40, 1.25, 440.0),
    ("PLACEHOLDER_I_R.wav", 1.35, 1.22, 554.0),
    ("PLACEHOLDER_I_L.wav", 1.30, 1.18, 622.0),
    ("PLACEHOLDER_A_R.wav", 1.55, 1.42, 698.0),
    ("PLACEHOLDER_A_L.wav", 1.60, 1.47, 784.0),
]
CHIME = ("PLACEHOLDER_chime.wav", 0.40)
SYNC_CHIME = ("PLACEHOLDER_sync_chime.wav", 0.30)


def _t(n, rate):
    return np.arange(n, dtype=np.float64) / float(rate)


def message_beep(duration_s, tone_end_s, freq, rate):
    """Silence, 4 Hz-modulated sine from LEAD_S to tone_end_s, silence to duration_s."""
    n = int(round(duration_s * rate))
    x = np.zeros(n, dtype=np.float64)
    i0 = int(round(LEAD_S * rate))
    i1 = int(round(tone_end_s * rate))
    m = i1 - i0
    t = _t(m, rate)
    tone = np.sin(2.0 * np.pi * freq * t) * (0.8 + 0.2 * np.cos(2.0 * np.pi * 4.0 * t))
    r = int(round(RAMP_S * rate))
    ramp = 0.5 - 0.5 * np.cos(np.pi * np.arange(r) / float(r))
    tone[:r] *= ramp
    tone[m - r:] *= ramp[::-1]
    tone *= MESSAGE_PEAK / np.max(np.abs(tone))
    x[i0:i1] = tone
    return x


def chime(duration_s, rate):
    """Non-directional bell: 1047 Hz + 1568 Hz, 5 ms attack, exponential decay, faded to zero."""
    n = int(round(duration_s * rate))
    t = _t(n, rate)
    y = np.sin(2 * np.pi * 1047.0 * t) + 0.6 * np.sin(2 * np.pi * 1568.0 * t)
    env = np.exp(-t / 0.09)
    a = int(round(0.005 * rate))
    env[:a] *= np.arange(a) / float(a)
    tail = int(round(0.02 * rate))
    env[n - tail:] *= np.linspace(1.0, 0.0, tail)
    y *= env
    return y * (CHIME_PEAK / np.max(np.abs(y)))


def sync_chime(duration_s, rate):
    """Sharp-onset burst (1 ms attack) for audio onset detection in the camera video."""
    n = int(round(duration_s * rate))
    t = _t(n, rate)
    y = np.sin(2 * np.pi * 2000.0 * t) + np.sin(2 * np.pi * 3000.0 * t)
    env = np.exp(-t / 0.08)
    a = int(round(0.001 * rate))
    env[:a] *= np.arange(a) / float(a)
    tail = int(round(0.02 * rate))
    env[n - tail:] *= np.linspace(1.0, 0.0, tail)
    y *= env
    return y * (SYNC_PEAK / np.max(np.abs(y)))


def write_wav(path, x, rate):
    """Write a float array in [-1, 1] as mono 16-bit PCM."""
    pcm = np.round(np.clip(x, -1.0, 1.0) * 32767.0).astype("<i2")
    w = wave.open(path, "wb")
    try:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(rate))
        w.writeframes(pcm.tobytes())
    finally:
        w.close()


def build(rate):
    """List of (file name, float samples)."""
    out = [(name, message_beep(d, we, f, rate)) for name, d, we, f in MESSAGES]
    out.append((CHIME[0], chime(CHIME[1], rate)))
    out.append((SYNC_CHIME[0], sync_chime(SYNC_CHIME[1], rate)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out-dir", default=DEFAULT_OUT, help="output folder (default: stimuli/)")
    ap.add_argument("--rate", type=int, default=48000, choices=(44100, 48000),
                    help="sample rate in Hz (default 48000)")
    ap.add_argument("--force", action="store_true", help="overwrite existing files")
    ap.add_argument("--list", action="store_true", help="print the table and exit")
    args = ap.parse_args(argv)

    if args.list:
        for name, d, we, f in MESSAGES:
            print("%-28s %.2f s  tone ends (placeholder word_end_s) %.2f s  %4.0f Hz"
                  % (name, d, we, f))
        print("%-28s %.2f s" % CHIME)
        print("%-28s %.2f s" % SYNC_CHIME)
        return 0

    if not os.path.isdir(args.out_dir):
        os.makedirs(args.out_dir)
    written, skipped = 0, 0
    for name, x in build(args.rate):
        assert name.startswith("PLACEHOLDER_")
        path = os.path.join(args.out_dir, name)
        if os.path.exists(path) and not args.force:
            print("exists, skipped (use --force): %s" % path)
            skipped += 1
            continue
        write_wav(path, x, args.rate)
        print("wrote %s  (%.3f s, %d Hz)" % (path, len(x) / float(args.rate), args.rate))
        written += 1
    print("%d written, %d skipped. These are PLACEHOLDER beeps, not the study stimuli."
          % (written, skipped))
    return 0


if __name__ == "__main__":
    sys.exit(main())
