"""Second pass on the robot message: locate it in time and decide right/left.

Uses results/audio_conditions.json (message type P / I / A from the full-clip
forced choice) and then, per video:
  1. slides a 2.5 s window (step 0.1 s) over the clip and scores the type's
     phrases (both sides) -> the window with the highest evidence locates the
     message; message onset = first window start whose score reaches 90 % of
     the peak evidence is not used, instead we take the *last* window start that
     still keeps >= 80 % of the peak (cutting into the phrase drops the score).
  2. on the located segment, compares right vs left phrase under several audio
     filters (ensemble) -> side and a side-margin.

Run with an environment that has `openai-whisper`.
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch
import whisper
from whisper.tokenizer import get_tokenizer

sys.path.insert(0, str(Path(__file__).parent))
from classify_audio import CANDIDATES, SR, load_audio  # noqa: E402

FILTERS = [
    "highpass=f=120,lowpass=f=6000,dynaudnorm=f=200:g=11",
    "highpass=f=200,lowpass=f=4000,dynaudnorm=f=150:g=7",
    "highpass=f=300,lowpass=f=3400,afftdn=nf=-25,dynaudnorm",
    "anull",
]
WIN = 2.5


@torch.no_grad()
def feats(model, mel):
    return model.embed_audio(mel[None])


@torch.no_grad()
def lp(model, tok, af, text):
    prefix = list(tok.sot_sequence_including_notimestamps)
    toks = tok.encode(" " + text.strip())
    seq = torch.tensor([prefix + toks + [tok.eot]], device=model.device)
    logits = model.logits(seq[:, :-1], af)[0].float()
    l = torch.log_softmax(logits, -1)
    tgt = seq[0, 1:]
    st = len(prefix) - 1
    return float(l[torch.arange(st, len(tgt)), tgt[st:]].sum())


def prep(model, a):
    mel = whisper.log_mel_spectrogram(whisper.pad_or_trim(a), n_mels=model.dims.n_mels).to(model.device)
    return mel.half() if next(model.parameters()).dtype == torch.float16 else mel


def main(video_dir, cond_json, out_json, model_name="large-v3"):
    model = whisper.load_model(model_name, device="cuda")
    model = model.half()
    for m in model.modules():
        if isinstance(m, torch.nn.LayerNorm):
            m.float()
    tok = get_tokenizer(True, num_languages=model.num_languages, language="tr", task="transcribe")
    sil = prep(model, np.zeros(int(SR * WIN), np.float32))
    conds = json.loads(Path(cond_json).read_text(encoding="utf-8"))
    allp = [t for v in CANDIDATES.values() for t in v]
    fs = feats(model, sil)
    null = {t: lp(model, tok, fs, t) for t in allp}
    out = {}
    for v in sorted(Path(video_dir).glob("*.MOV")):
        typ = conds[v.stem]["condition"].split("-")[0]
        if typ == "P":
            phrases = CANDIDATES["P"]
        else:
            phrases = CANDIDATES[f"{typ}-R"] + CANDIDATES[f"{typ}-L"]
        a = load_audio(v)
        dur = len(a) / SR
        ts = np.arange(0, max(0.1, dur - 1.0), 0.1)
        ev = []
        for t0 in ts:
            seg = a[int(t0 * SR):int((t0 + WIN) * SR)]
            f = feats(model, prep(model, seg))
            ev.append(max(lp(model, tok, f, p) - null[p] for p in phrases))
        ev = np.array(ev)
        ipk = int(np.argmax(ev))
        # onset: latest window start (<= peak) that still holds >= 80% of peak evidence
        ok = np.where(ev[: ipk + 1] < 0.8 * ev[ipk])[0]
        # scan forward from peak: windows starting after the onset lose the phrase start
        after = np.where(ev[ipk:] < 0.8 * ev[ipk])[0]
        onset = ts[ipk + after[0] - 1] if len(after) else ts[ipk]
        seg0 = max(0.0, onset - 0.4)
        rec = dict(type=typ, peak_t=float(ts[ipk]), peak_ev=float(ev[ipk]), msg_onset=float(onset),
                   evidence_curve=[round(float(x), 2) for x in ev])
        if typ != "P":
            diffs = []
            for af in FILTERS:
                aa = load_audio(v, af=af)
                f = feats(model, prep(model, aa[int(seg0 * SR):int((seg0 + WIN + 0.5) * SR)]))
                sR = max(lp(model, tok, f, p) - null[p] for p in CANDIDATES[f"{typ}-R"])
                sL = max(lp(model, tok, f, p) - null[p] for p in CANDIDATES[f"{typ}-L"])
                diffs.append(sR - sL)
            rec["side_diffs_R_minus_L"] = [round(d, 2) for d in diffs]
            rec["side"] = "R" if np.mean(diffs) > 0 else "L"
            rec["side_votes_R"] = int(np.sum(np.array(diffs) > 0))
        out[v.stem] = rec
        print(v.stem, typ, f"onset={onset:.1f}s peak={ts[ipk]:.1f}s ev={ev[ipk]:.1f}",
              rec.get("side", ""), rec.get("side_diffs_R_minus_L", ""), flush=True)
    Path(out_json).write_text(json.dumps(out, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main(*sys.argv[1:])
