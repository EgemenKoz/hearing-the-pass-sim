"""Descriptive table, tests, effect sizes and a planning aid from results/walks.csv.

Prints everything and writes results/summary.md. SciPy is imported only where it is
needed, so the descriptive functions also work without it.
"""
import csv
import itertools
import math
import statistics
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent
WALKS = HERE / "walks.csv"
SUMMARY = HERE / "summary.md"
CONDITIONS = ("P", "I", "A")
PAIRS = (("I", "A"), ("I", "P"), ("A", "P"))
ALPHA = 0.05
POWER = 0.80
TRUE_DIFFERENCES_CM = (10, 15, 20)


def load(path=WALKS):
    with open(str(path), newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    for row in rows:
        row["peak_d_cm"] = float(row["peak_d_cm"])
        row["latency_s"] = float(row["latency_s"]) if row["latency_s"] else None
    return rows


def main_set(rows):
    return [r for r in rows if r["in_main_analysis"] == "yes"]


def describe(rows):
    """Per condition: walk counts, first-move counts, peak means and median latency."""
    out = {}
    for cond in CONDITIONS:
        walks = [r for r in rows if r["condition"] == cond]
        peaks = [r["peak_d_cm"] for r in walks]
        latencies = [r["latency_s"] for r in walks if r["latency_s"] is not None]
        out[cond] = {
            "walks": len(walks),
            "expected": sum(r["first_move"] == "expected" for r in walks),
            "wrong": sum(r["first_move"] == "wrong" for r in walks),
            "none": sum(r["first_move"] == "none" for r in walks),
            "mean_peak": statistics.mean(peaks),
            "mean_abs_peak": statistics.mean(abs(p) for p in peaks),
            "median_latency": statistics.median(latencies),
            "walks_with_latency": len(latencies),
        }
    return out


def participant_means(rows):
    """{participant: {condition: mean signed peak}} for participants with all conditions."""
    out = {}
    for person in sorted({r["participant"] for r in rows}):
        means = {}
        for cond in CONDITIONS:
            peaks = [r["peak_d_cm"] for r in rows
                     if r["participant"] == person and r["condition"] == cond]
            if peaks:
                means[cond] = statistics.mean(peaks)
        if len(means) == len(CONDITIONS):
            out[person] = means
    return out


def friedman(means):
    from scipy import stats

    columns = [[m[c] for m in means.values()] for c in CONDITIONS]
    result = stats.friedmanchisquare(*columns)
    n = len(means)
    return {"n": n, "chi2": result.statistic, "p": result.pvalue,
            "kendall_w": result.statistic / (n * (len(CONDITIONS) - 1))}


def wilcoxon_exact(diffs):
    """Two-sided exact signed-rank test by listing all sign patterns (small samples only).

    Done here because SciPy versions treat tied differences differently. Zeros are dropped.
    Returns (W, p, matched-pairs rank-biserial correlation).
    """
    from scipy import stats

    used = [d for d in diffs if d != 0]
    ranks = stats.rankdata([abs(d) for d in used])
    total = sum(ranks)
    plus = sum(r for r, d in zip(ranks, used) if d > 0)
    w = min(plus, total - plus)
    extreme = 0
    for signs in itertools.product((0, 1), repeat=len(used)):
        other = sum(r for r, s in zip(ranks, signs) if s)
        extreme += min(other, total - other) <= w
    return w, extreme / 2 ** len(used), (2 * plus - total) / total


def paired(means, first, second):
    """Paired comparison of participant means, first minus second."""
    from scipy import stats

    diffs = [m[first] - m[second] for m in means.values()]
    n = len(diffs)
    mean = statistics.mean(diffs)
    sd = statistics.stdev(diffs)
    half = stats.t.ppf(1 - ALPHA / 2, n - 1) * sd / math.sqrt(n)
    w, p, rank_biserial = wilcoxon_exact(diffs)
    return {"n": n, "mean": mean, "sd": sd, "ci_low": mean - half, "ci_high": mean + half,
            "w": w, "p": p, "dz": mean / sd, "rank_biserial": rank_biserial}


def participants_needed(difference, sd, alpha=ALPHA, power=POWER):
    """Smallest n for a two-sided paired t-test.

    The squared t statistic follows a noncentral F distribution with (1, n - 1) degrees of
    freedom, which gives the two-sided power in one call.
    """
    from scipy import stats

    for n in range(3, 10000):
        with warnings.catch_warnings():
            # Old SciPy versions warn inside ncf.sf although the value is correct.
            warnings.simplefilter("ignore", RuntimeWarning)
            critical = stats.f.ppf(1 - alpha, 1, n - 1)
            achieved = stats.ncf.sf(critical, 1, n - 1, n * (difference / sd) ** 2)
        if achieved >= power:
            return n
    raise ValueError("more than 10000 participants needed")


def table(header, lines):
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    out += ["| " + " | ".join(str(c) for c in line) + " |" for line in lines]
    return out + [""]


def report_set(title, rows):
    desc = describe(rows)
    means = participant_means(rows)
    out = ["## %s (%d walks)" % (title, len(rows)), "",
           "### Descriptive table (per walk)", ""]
    out += table(["measure"] + list(CONDITIONS), [
        ["walks"] + [desc[c]["walks"] for c in CONDITIONS],
        ["first move expected / wrong / none"] +
        ["%(expected)d / %(wrong)d / %(none)d" % desc[c] for c in CONDITIONS],
        ["mean signed peak (cm)"] + ["%.1f" % desc[c]["mean_peak"] for c in CONDITIONS],
        ["mean absolute peak (cm)"] + ["%.1f" % desc[c]["mean_abs_peak"] for c in CONDITIONS],
        ["median time of first move (s)"] +
        ["%.2f" % desc[c]["median_latency"] for c in CONDITIONS],
        ["walks with a time"] + [desc[c]["walks_with_latency"] for c in CONDITIONS],
    ])
    out += ["### Participant means (mean signed peak, cm)", ""]
    out += table(["participant"] + list(CONDITIONS),
                 [[p] + ["%.1f" % m[c] for c in CONDITIONS] for p, m in means.items()])
    left_out = sorted({r["participant"] for r in rows} - set(means))
    if left_out:
        out += ["Not in the tests (a condition is missing): %s." % ", ".join(left_out), ""]
    f = friedman(means)
    out += ["### Tests on participant means", "",
            "Friedman test over P, I, A: n = %(n)d, chi2 = %(chi2).2f, p = %(p).2f, "
            "Kendall's W = %(kendall_w).2f." % f, ""]
    lines = []
    for first, second in PAIRS:
        r = paired(means, first, second)
        lines.append(["%s minus %s" % (first, second), r["n"], "%.1f" % r["mean"],
                      "%.1f to %.1f" % (r["ci_low"], r["ci_high"]), "%g" % r["w"],
                      "%.2f" % r["p"], "%.2f" % r["dz"], "%.2f" % r["rank_biserial"]])
    out += table(["comparison", "n", "mean difference (cm)", "95% CI (t, cm)", "Wilcoxon W",
                  "p", "Cohen's dz", "rank-biserial r"], lines)
    return out


def planning(sets):
    out = ["## Planning aid for a larger study (rough, not a result)", "",
           "Participants needed for a two-sided paired t-test of I against A "
           "(alpha %.2f, power %.0f%%)." % (ALPHA, POWER * 100),
           "The SD comes from very few participants, so it is very uncertain.", ""]
    sds = [paired(participant_means(rows), "I", "A")["sd"] for _, rows in sets]
    header = ["true I minus A difference"]
    header += ["%s, SD %.1f cm" % (name, sd) for (name, _), sd in zip(sets, sds)]
    out += table(header, [["%d cm" % d] + [participants_needed(d, sd) for sd in sds]
                          for d in TRUE_DIFFERENCES_CM])
    return out


def build_summary(rows):
    out = ["# Movement results", "",
           "Generated by `results/analyse.py` from `results/walks.csv`. Do not edit by hand.",
           "Positive peak means movement in the expected direction.",
           "The input holds whole centimetres, so a mean can differ by up to about 1 cm from",
           "the report, which was computed from unrounded values.",
           "P values are not corrected for multiple comparisons, and the samples are very small.",
           ""]
    out += report_set("Main analysis", main_set(rows))
    out += report_set("All filmed walks", rows)
    out += planning([("main analysis", main_set(rows)), ("all walks", rows)])
    return "\n".join(out)


def main():
    text = build_summary(load())
    SUMMARY.write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
