# Stimuli: recording instructions and manifest

This folder holds the audio the robot plays. `manifest.yaml` lists it (format below), and the pass
controller and session runner read only that file.

**Right now every file here is a PLACEHOLDER.** The `PLACEHOLDER_*.wav` files are sine beeps
made by `scripts/make_placeholder_stimuli.py`, and every `word_end_s` is a placeholder value.
They exist so the pipeline can run in simulation. They are not stimuli. Never run a participant
with them: `python scripts/stimuli_check.py --strict` fails (exit 2) while any placeholder is in use.

## What to record

| file (suggested name) | used by | text (exact, docs/INTERFACES.md §1) | direction word |
|---|---|---|---|
| `P.wav` | `P_R` and `P_L` | "Approaching behind you." | none (use the end of "you") |
| `I_R.wav` | `I_R` (robot passes on the right) | "Passing on your right." | "right" |
| `I_L.wav` | `I_L` | "Passing on your left." | "left" |
| `A_R.wav` | `A_R` (robot passes on the right) | "Please move to your **left**." | "left" |
| `A_L.wav` | `A_L` | "Please move to your **right**." | "right" |
| `chime.wav` | every message | the one short, non-directional chime | – |
| `sync_chime.wav` | start of each block | sync sound for video ↔ log alignment | – |

- Both P entries use **one** recording because the text is identical. If you record P twice
  (one take for `P_R` and one for `P_L`), the two takes must have the same length and level.
- Watch the A mapping: when the robot passes on the participant's right (`A_R`), the message
  asks them to move to their **left**.

## Voice and recording

- **Same voice for all messages.** Use one speaker or one TTS voice, in one session, with the
  same settings, microphone and distance. Read in a neutral, calm tone at the same pace, without
  stressing the direction word more than the rest.
- With TTS: write down the engine, voice, version, rate and pitch under `recording:` in
  `manifest.yaml`, and generate every message in one run.
- With a human speaker: use a quiet room and a pop filter, keep the mouth about 20 cm from the
  mic, and record 3 or more takes of each message. Pick takes of similar speed. The I and A
  messages should differ only in the direction word, so their lengths should be close.
- Keep the raw takes outside the repository (or in `stimuli/raw/`, not referenced by the
  manifest).

## File format and editing (e.g. Audacity)

1. Use **mono, 16-bit PCM WAV, 48 kHz** (44.1 kHz is accepted). Use **one sample rate for every
   file**. In Audacity: Tracks → Mix → Mix Stereo Down to Mono; Tracks → Resample (48000);
   File → Export → WAV, "Signed 16-bit PCM".
2. **Trim leading silence to about 10–20 ms.** The robot stamps `message_onset` when `aplay`
   starts the file, so any silence at the start adds a delay that is not logged.
   `stimuli_check.py` warns if the sound starts more than 0.10 s into the file.
3. **Trim trailing silence to 100 ms or less.** The file length is used as `message_end`.
4. **Loudness normalisation.** Give every message the same speech loudness. For example, use
   Audacity's Effect → Loudness Normalization (perceived loudness, e.g. −20 LUFS) on each file,
   with the peak at −1 dBFS or lower and no clipping. `stimuli_check.py` compares the gated RMS
   of the message files and warns if they differ by more than 1 dB.
5. Do all editing **before** measuring `word_end_s`. Any later edit, such as a trim, invalidates
   the measurement.
6. Use the file names from the table. Never use the `PLACEHOLDER_` prefix for real files. If a
   file changes after a pilot, give it a new name (e.g. `I_R_v2.wav`) so old logs stay
   unambiguous.

## Chime and sync chime

- **Chime:** one short (about 0.3–0.5 s) non-directional sound, the same file before every
  message. Its level should be equal to or slightly below the speech. The gap from chime onset
  to message onset is `chime_to_message_s` (currently 0.60 s, a design value the team should
  confirm). It must be at least as long as the chime (the checker warns otherwise) and the same
  for every stimulus (the checker reports an error otherwise).
- **Sync chime:** a different sound with a sharp onset (about 0.2–0.5 s), played at the start of
  each block while E1 claps in front of the camera (protocol §6). `tracking/sync.py` detects its
  onset in the phone video.
- A synthesized tone is a valid choice for either one. If you adopt one, save it under a real
  name (e.g. `chime.wav`), set the `*_placeholder` flags to `false`, and describe it under
  `recording:`.

## Measuring `word_end_s`

`word_end_s` is the time from the **first sample of the message file** to the **end of the
direction word**. For P it is the end of the utterance ("you"). Do not count from the chime.
t0 = `message_onset + word_end_s` anchors the primary measure B1.

1. Open the final, trimmed and normalised WAV in Audacity (or Praat).
2. Set the selection time format to "hh:mm:ss + milliseconds". Zoom in on the last word.
3. Put the cursor where the energy of the direction word ends: after the final /t/ release burst
   of "right" or "left" (for P, the end of the voicing of "you"). Use the spectrogram view if the
   waveform is unclear. Ignore breath noise.
4. Read the cursor position in seconds, rounded to 0.01 s.
5. A second team member measures the same file independently. If the two values differ by more
   than 0.02 s, look again together. Enter the mean.
6. In `manifest.yaml`, set `word_end_s: <value>`, `word_end_status: measured` and fill in
   `recording.word_end_measured_by`.

`stimuli_check.py` warns if `word_end_s` is more than 0.15 s away from the audible end of the
file. The direction word is the last word of every message, so the two should be close.

## Switching the manifest from placeholders to the real recordings

1. Copy the WAVs into `stimuli/`.
2. Edit each entry: `file`, `word_end_s`, `word_end_status: measured`, `placeholder: false`.
3. Set `chime_file` (top level and in each entry), `sync_chime_file`, and set `placeholder`,
   `chime_placeholder` and `sync_chime_placeholder` to `false`.
4. Run `python scripts/stimuli_check.py --strict`. It must end with `exit 0`. Write the
   printed manifest hash in the lab notes; the session runner also stores it in `session.json`.
5. On the robot, find the USB speaker with `aplay -L`, set `audio.aplay_device` in
   `config/experiment.yaml`, and test with `aplay -D <device> stimuli/I_R.wav`.
6. Set the volume once and measure it in dB(A) at 2 m (`audio.volume_note`). Do not touch it
   again for the rest of the study.
7. Do not change any file after the first real participant. If a change is unavoidable, the
   manifest hash changes and the sessions before and after can be told apart.

## Manifest format (`manifest.yaml`)

Top level: `version`, `placeholder` (true while this is the placeholder set), `chime_file`,
`chime_placeholder`, `sync_chime_file`, `sync_chime_placeholder`, `chime_to_message_s`
(default for entries), `recording` (documentation only) and `stimuli` (a list of exactly the six
entries `P_R P_L I_R I_L A_R A_L`).

Each entry has `id`, `message` (P/I/A), `side` (L/R), `text`, `file`, `chime_file`,
`chime_to_message_s`, `word_end_s`, `word_end_status` (`PLACEHOLDER` | `measured`) and
`placeholder` (bool). Paths are relative to `manifest.yaml`. `duration_s` is not written in the
manifest: it is read from the WAV header.

Regenerate the placeholders (deterministic, so the bytes come out identical):
`python scripts/make_placeholder_stimuli.py --force`.
