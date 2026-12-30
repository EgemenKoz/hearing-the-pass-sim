"""Forced-choice classification of the robot's spoken message with Whisper.

The robot's voice is faint in the phone recordings, so free transcription
hallucinates. Instead we score each candidate phrase with Whisper by teacher
forcing:  S(c) = log p(c | audio) - log p(c | silence).
Subtracting the silence score removes the language-model prior of each phrase
(length, frequency), leaving the evidence contributed by the audio.

The winning phrase is then force-aligned to get word onsets (message onset and
direction-word onset).

Run with an environment that has `openai-whisper` installed.
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import torch
import whisper
from whisper.timing import find_alignment
from whisper.tokenizer import get_tokenizer

SR = 16000
CANDIDATES = {
    "I-R": ["Sağınızdan yaklaşıyorum.", "Sağınızdan geçiyorum."],
    "I-L": ["Solunuzdan yaklaşıyorum.", "Solunuzdan geçiyorum."],
    "P": ["Arkanızdan yaklaşıyorum."],
    "A-R": ["Sağınıza geçin lütfen."],
    "A-L": ["Solunuza geçin lütfen."],
}


def load_audio(path, af="highpass=f=120,lowpass=f=6000,dynaudnorm=f=200:g=11"):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", str(path), "-ac", "1", "-ar", str(SR),
                          "-af", af, "-f", "f32le", "-"], capture_output=True, check=True).stdout
    return np.frombuffer(raw, np.float32).copy()


@torch.no_grad()
def text_logprob(model, tok, mel, text):
    prefix = list(tok.sot_sequence_including_notimestamps)
    toks = tok.encode(" " + text.strip())
    seq = torch.tensor([prefix + toks + [tok.eot]], device=model.device)
    audio_features = model.embed_audio(mel[None])
    logits = model.logits(seq[:, :-1], audio_features)[0].float()
    lp = torch.log_softmax(logits, -1)
    tgt = seq[0, 1:]
    start = len(prefix) - 1
    return float(lp[torch.arange(start, len(tgt)), tgt[start:]].sum()), len(toks) + 1


def main(video_dir, out_json, model_name="large-v3"):
    model = whisper.load_model(model_name, device="cuda" if torch.cuda.is_available() else "cpu")
    tok = get_tokenizer(model.is_multilingual, num_languages=model.num_languages, language="tr", task="transcribe")
    half = model.device.type == "cuda"
    if half:  # fp16 weights (fits 8 GB GPUs); whisper's LayerNorm runs in fp32
        model = model.half()
        for m in model.modules():
            if isinstance(m, torch.nn.LayerNorm):
                m.float()
    n_mels = model.dims.n_mels
    silence = whisper.log_mel_spectrogram(np.zeros(SR * 30, np.float32), n_mels=n_mels).to(model.device)
    if half:
        silence = silence.half()
    null = {t: text_logprob(model, tok, silence, t)[0] for v in CANDIDATES.values() for t in v}

    res = {}
    for v in sorted(Path(video_dir).glob("*.MOV")):
        audio = load_audio(v)
        nframes = len(audio) // 160
        mel = whisper.log_mel_spectrogram(whisper.pad_or_trim(audio), n_mels=n_mels).to(model.device)
        if half:
            mel = mel.half()
        scores = {}
        for cond, texts in CANDIDATES.items():
            best = max(((text_logprob(model, tok, mel, t)[0] - null[t], t) for t in texts))
            scores[cond] = best
        ranked = sorted(scores.items(), key=lambda kv: -kv[1][0])
        cond, (s, text) = ranked[0]
        margin = s - ranked[1][1][0]
        # alignment of the winning phrase for word onsets
        toks = tok.encode(" " + text)
        words = find_alignment(model, tok, toks, mel, min(nframes, 3000))
        wl = [dict(w=w.word, t0=float(w.start), t1=float(w.end), p=float(w.probability)) for w in words]
        res[v.stem] = dict(condition=cond, phrase=text, score=s, margin=margin,
                           all_scores={k: round(val[0], 2) for k, val in scores.items()},
                           msg_onset=wl[0]["t0"] if wl else None,
                           msg_offset=wl[-1]["t1"] if wl else None, words=wl)
        print(f"{v.stem} {cond:4s} margin={margin:6.2f} onset={res[v.stem]['msg_onset']:.2f}s  "
              + " ".join(f"{k}:{val[0]:.1f}" for k, val in scores.items()), flush=True)
    Path(out_json).write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], *(sys.argv[3:4]))
