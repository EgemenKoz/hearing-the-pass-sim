"""Per-walk metrics, condition comparison and figures.

Inputs
  data/annotations.csv          video, participant, condition, robot_side, ...
  results/calibration.json      floor calibration per video
  results/pose/<video>.npz      YOLO11-pose tracks
  results/audio_refined.json    message onset per video

Sign convention
  lat > 0 = participant's left. For every walk the *expected* (safe / instructed)
  direction e is:
     I-R ("Sağınızdan geçiyorum", robot passes right) -> move LEFT  (e=+1)
     I-L                                              -> move RIGHT (e=-1)
     A-R ("Sağınıza geçin lütfen")                    -> move RIGHT (e=-1)
     A-L                                              -> move LEFT  (e=+1)
     P   (no side given)          -> away from the robot's actual passing side
  D(t) = e * (lat(t) - lat0), lat0 = mean lateral position in the 1 s before the
  message onset. D > 0: moved in the expected direction, D < 0: wrong way.
"""
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd
from scipy import stats

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
from trajectories import walk_trajectory  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
TILE = 33.0
THR = 10.0       # cm, lateral threshold for a "response" (> 2x typical gait sway)
SUSTAIN = 0.2    # s
T_PRIMARY = 1.5  # s after message onset (proposal's D(T))
TYPE_NAME = {"P": "P – Arkanızdan yaklaşıyorum", "I": "I – Sağınızdan/Solunuzdan geçiyorum",
             "A": "A – Sağınıza/Solunuza geçin lütfen"}
COL = {"P": "#4C72B0", "I": "#DD8452", "A": "#55A868"}


def expected_dir(cond, robot_side):
    if cond in ("I-R", "A-L"):
        return +1
    if cond in ("I-L", "A-R"):
        return -1
    if cond == "P":
        return {"R": +1, "L": -1}.get(robot_side, np.nan)
    return np.nan


def first_sustained(t, x, thr, sustain):
    n = max(1, int(round(sustain * 30)))
    above = np.abs(x) >= thr
    for i in range(len(x) - n):
        if above[i:i + n].all() and np.ptp(np.sign(x[i:i + n])) == 0:
            return i
    return None


def walk_metrics(tr, onset, e):
    pre = tr[(tr.t >= onset - 1.0) & (tr.t < onset)]
    if len(pre) < 10:
        pre = tr[tr.t < tr.t.min() + 1.0]
    lat0 = pre.lat.mean()
    sway = pre.lat_raw.std()
    post = tr[tr.t >= onset].reset_index(drop=True)
    D = e * (post.lat.values - lat0)
    t = post.t.values - onset
    lat_start = tr[tr.t < tr.t.min() + 1.0].lat.mean()
    Ds = e * (post.lat.values - lat_start)
    m = dict(lat0=lat0, lat_start=lat_start, pre_move=e * (lat0 - lat_start), pre_sway_sd=sway, n_post=len(post), t_end=t[-1] if len(t) else np.nan)
    m["D_T"] = float(np.interp(T_PRIMARY, t, D)) if len(t) and t[-1] >= T_PRIMARY else np.nan
    if len(D):
        k = int(np.argmax(np.abs(D)))
        m["D_peak"] = float(D[k]); m["t_peak"] = float(t[k])
        m["D_max_expected"] = float(D.max()); m["D_max_wrong"] = float(max(0, -D.min()))
        m["D_final"] = float(np.mean(D[-15:]))
        ks = int(np.argmax(np.abs(Ds)))
        m["D_peak_from_start"] = float(Ds[ks])
        i = first_sustained(t, D, THR, SUSTAIN)
        if i is None:
            m.update(first_dir="none", latency=np.nan, correction=False)
        else:
            m["first_dir"] = "expected" if D[i] > 0 else "wrong"
            m["latency"] = float(t[i])
            later = D[i:]
            m["correction"] = bool(D[i] < 0 and later.max() >= THR)
    # walking speed (cm/s) before vs 0-2 s after the message
    sp_pre = tr[(tr.t >= onset - 1.0) & (tr.t < onset)].speed.mean()
    sp_post = tr[(tr.t >= onset) & (tr.t < onset + 2.0)].speed.mean()
    m.update(speed_pre=sp_pre, speed_post=sp_post, speed_change=sp_post - sp_pre)
    return m, (t, D)


def main():
    ann = pd.read_csv(ROOT / "data/annotations.csv")
    cal = json.loads((ROOT / "results/calibration.json").read_text())
    aud = json.loads((ROOT / "results/audio_refined.json").read_text())
    rows, curves = [], {}
    for _, a in ann.iterrows():
        v = a.video
        tr, fps = walk_trajectory(ROOT / f"results/pose/{v}.npz", cal[v])
        tr.to_csv(ROOT / f"results/trajectories/{v}.csv", index=False)
        onset = aud[v]["msg_onset"]
        e = expected_dir(a.condition, a.robot_side)
        m, cur = walk_metrics(tr, onset, e if not np.isnan(e) else 1)
        if np.isnan(e):
            for k in ("D_T", "D_peak", "D_max_expected", "D_max_wrong", "D_final", "D_peak_from_start", "pre_move"):
                m[k] = np.nan
            m["first_dir"] = "n/a"
        curves[v] = cur
        rows.append(dict(video=v, participant=a.participant, condition=a.condition,
                         type=a.condition.split("-")[0], robot_side=a.robot_side, expected_dir=e,
                         msg_onset=onset, flag=str(a.note) if isinstance(a.note, str) else "", **m))
    df = pd.DataFrame(rows)
    df["abs_peak_cm"] = df.D_peak.abs()
    df["peak_tiles"] = df.D_peak / TILE
    df["correct"] = df.first_dir.map({"expected": 1, "wrong": 0, "none": np.nan})
    df.to_csv(ROOT / "results/walk_metrics.csv", index=False, float_format="%.2f")

    # ---------- summaries ----------
    typ = df.groupby("type").agg(
        n=("video", "count"),
        D_T_mean=("D_T", "mean"), D_T_sd=("D_T", "std"),
        peak_mean=("D_peak", "mean"), peak_sd=("D_peak", "std"),
        abs_peak_mean=("abs_peak_cm", "mean"),
        final_mean=("D_final", "mean"),
        n_expected=("first_dir", lambda s: (s == "expected").sum()),
        n_wrong=("first_dir", lambda s: (s == "wrong").sum()),
        n_none=("first_dir", lambda s: (s == "none").sum()),
        n_correction=("correction", "sum"),
        latency_mean=("latency", "mean"),
        speed_change_mean=("speed_change", "mean"),
    ).reindex(["P", "I", "A"])
    typ.to_csv(ROOT / "results/summary_by_type.csv", float_format="%.2f")

    # sensitivity: (a) peak measured from walk start, (b) excluding protocol deviations / unclear walks
    clean = df[~df.flag.str.contains("DEVIATION|unclear", case=False)]
    clean = clean[clean.video != "IMG_4472"]  # S1 A pair: robot route conflicts with the message
    sens = pd.DataFrame({
        "peak_from_start_all": df.groupby("type").D_peak_from_start.mean(),
        "peak_clean": clean.groupby("type").D_peak.mean(),
        "n_clean": clean.groupby("type").video.count(),
        "expected_first_clean": clean.groupby("type").first_dir.apply(lambda s: (s == "expected").sum()),
        "wrong_first_clean": clean.groupby("type").first_dir.apply(lambda s: (s == "wrong").sum()),
    }).reindex(["P", "I", "A"])
    sens.to_csv(ROOT / "results/sensitivity.csv", float_format="%.2f")
    print(sens.to_string())
    cond = df.groupby("condition").agg(n=("video", "count"), D_T=("D_T", "mean"), peak=("D_peak", "mean"),
                                       final=("D_final", "mean"),
                                       expected=("first_dir", lambda s: (s == "expected").sum()),
                                       wrong=("first_dir", lambda s: (s == "wrong").sum()),
                                       none=("first_dir", lambda s: (s == "none").sum()),
                                       latency=("latency", "mean"))
    cond.to_csv(ROOT / "results/summary_by_condition.csv", float_format="%.2f")

    # participant x type means (repeated measures)
    pt = df.pivot_table(index="participant", columns="type", values="D_peak", aggfunc="mean")[["P", "I", "A"]]
    pt_T = df.pivot_table(index="participant", columns="type", values="D_T", aggfunc="mean")[["P", "I", "A"]]
    pt.to_csv(ROOT / "results/participant_by_type_peak.csv", float_format="%.1f")
    tests = []
    for name, tab in [("D_peak", pt), ("D_T(1.5s)", pt_T)]:
        c = tab.dropna()
        if len(c) >= 3:
            fr = stats.friedmanchisquare(c.P, c.I, c.A)
            tests.append(dict(metric=name, test="Friedman P vs I vs A", n=len(c), stat=fr.statistic, p=fr.pvalue))
        for x, y in [("I", "A"), ("P", "I"), ("P", "A")]:
            cc = tab[[x, y]].dropna()
            if len(cc) >= 3:
                w = stats.wilcoxon(cc[x], cc[y])
                tests.append(dict(metric=name, test=f"Wilcoxon {x} vs {y}", n=len(cc), stat=w.statistic, p=w.pvalue,
                                  mean_diff=(cc[x] - cc[y]).mean()))
    pd.DataFrame(tests).to_csv(ROOT / "results/tests.csv", index=False, float_format="%.3f")

    # ---------- figures ----------
    fig_dir = ROOT / "figures"
    # 1. D(t) curves per type
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.5), sharey=True)
    for ax, ty in zip(axs, ["P", "I", "A"]):
        for v in df[df.type == ty].video:
            t, D = curves[v]
            r = df[df.video == v].iloc[0]
            ax.plot(t, D, color=COL[ty], alpha=.6, lw=1.2)
            ax.text(t[-1], D[-1], f" {r.participant}", fontsize=7, va="center")
        ax.axhline(0, c="k", lw=.8); ax.axhline(THR, c="grey", ls=":", lw=.8); ax.axhline(-THR, c="grey", ls=":", lw=.8)
        ax.axvline(T_PRIMARY, c="grey", ls="--", lw=.8)
        ax.set_title(TYPE_NAME[ty], fontsize=10); ax.set_xlabel("time since message onset (s)")
        ax.grid(alpha=.3)
    axs[0].set_ylabel("lateral displacement D (cm)\n+ expected/away from robot, − wrong way")
    plt.tight_layout(); plt.savefig(fig_dir / "D_curves_by_type.png", dpi=130); plt.close()

    # 2. peak displacement per type, participant lines
    fig, ax = plt.subplots(figsize=(6, 4.5))
    for p, r in pt.iterrows():
        ax.plot([0, 1, 2], r.values, "-o", color="grey", alpha=.5, ms=4)
        ax.text(2.05, r.values[2] if not np.isnan(r.values[2]) else r.values[1], p, fontsize=7, va="center")
    ax.plot([0, 1, 2], pt.mean().values, "-o", color="k", lw=2.5, label="mean")
    ax.axhline(0, c="k", lw=.6)
    ax.set_xticks([0, 1, 2], ["P\n(presence)", "I\n(robot's side)", "A\n(instruction)"])
    ax.set_ylabel("peak lateral displacement (cm)\n+ expected direction")
    ax2 = ax.secondary_yaxis("right", functions=(lambda x: x / TILE, lambda x: x * TILE)); ax2.set_ylabel("tiles (33 cm)")
    ax.set_title("Peak lateral escape per participant"); ax.grid(alpha=.3)
    plt.tight_layout(); plt.savefig(fig_dir / "peak_by_type.png", dpi=130); plt.close()

    # 3. first-direction stacked bars
    fig, ax = plt.subplots(figsize=(6, 4))
    bottom = np.zeros(3)
    for lab, c in [("expected", "#55A868"), ("wrong", "#C44E52"), ("none", "#BBBBBB")]:
        vals = typ[f"n_{lab}"].values
        ax.bar(["P", "I", "A"], vals, bottom=bottom, color=c, label=lab)
        bottom += vals
    ax.set_ylabel("walks"); ax.set_title(f"First sustained lateral move (≥{THR:.0f} cm)"); ax.legend()
    plt.tight_layout(); plt.savefig(fig_dir / "first_direction.png", dpi=130); plt.close()

    # 4. top-view trajectories, all walks
    parts = sorted(df.participant.unique())
    fig, axs = plt.subplots(1, len(parts), figsize=(3.2 * len(parts), 6), sharey=True)
    for ax, p in zip(axs, parts):
        for _, r in df[df.participant == p].iterrows():
            tr = pd.read_csv(ROOT / f"results/trajectories/{r.video}.csv")
            ls = "-" if r.type != "P" else "--"
            ax.plot(tr.lat, tr.depth / 100, ls, color=COL[r.type], lw=1.5,
                    label=f"{r.condition} ({r.video[-4:]})")
            k = np.argmin(np.abs(tr.t - r.msg_onset))
            ax.plot(tr.lat.iloc[k], tr.depth.iloc[k] / 100, "k*", ms=9)
        for xg in np.arange(-5, 6) * TILE:
            ax.axvline(xg, c="#dddddd", lw=.6, zorder=0)
        ax.set_xlim(-110, 110); ax.set_title(p); ax.set_xlabel("← right   lateral (cm)   left →")
        ax.legend(fontsize=7, loc="lower left")
    axs[0].set_ylabel("distance to camera (m)")
    fig.suptitle("Top-view foot trajectories (walking toward camera); ★ = message onset; grid = 33 cm tiles")
    plt.tight_layout(); plt.savefig(fig_dir / "trajectories_topview.png", dpi=120); plt.close()

    print(typ.T.to_string())
    print(pd.DataFrame(tests).to_string())
    return df


if __name__ == "__main__":
    (ROOT / "results/trajectories").mkdir(exist_ok=True)
    main()
