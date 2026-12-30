"""Simulated sample sizes for I against A: python results/sample_size.py

The proposal planned to compare 24, 36, 48 and 60 participants by simulation. Each simulated
person has an own I minus A difference (mean = assumed true difference), and every walk adds
noise. Both spreads are estimated from the pilot walks. The test is a two-sided paired t-test on
the person means, which for this balanced design equals the test of the message effect in a mixed
model with random message effects per person.

Rough planning aid, not a result: the spreads come from five or six people, and from the peak
movement, not from the endpoint proposed for the next study.
"""
import math
import statistics

import numpy as np

from analyse import ALPHA, load, main_set, participant_means

PARTICIPANTS = (24, 36, 48, 60)
TRUE_DIFFERENCES_CM = (0, 10, 15, 20)
WALKS_PER_MESSAGE = (2, 8)      # the pilot, the proposal
RUNS = 20000
SEED = 466


def walk_sd(rows):
    """Pooled SD between walks of the same person with the same message (cm)."""
    groups = {}
    for r in rows:
        groups.setdefault((r["participant"], r["condition"]), []).append(r["peak_d_cm"])
    groups = [g for g in groups.values() if len(g) > 1]
    squares = sum((len(g) - 1) * statistics.variance(g) for g in groups)
    return math.sqrt(squares / sum(len(g) - 1 for g in groups))


def person_sd(rows, noise_sd):
    """SD between people of the true I minus A difference (cm); 0 if noise explains it all."""
    people = participant_means(rows)
    observed = statistics.variance([m["I"] - m["A"] for m in people.values()])
    counts = [sum(r["participant"] == p and r["condition"] == c for r in rows)
              for p in people for c in "IA"]
    noise = noise_sd ** 2 * sum(1.0 / n for n in counts) / len(people)
    return math.sqrt(max(0.0, observed - noise))


def power(n, difference, between_sd, noise_sd, walks, rng, runs=RUNS):
    """Share of simulated studies with p < ALPHA."""
    from scipy import stats

    true = rng.normal(difference, between_sd, (runs, n))
    noise = rng.normal(0.0, noise_sd / math.sqrt(walks), (2, runs, n))   # mean of `walks` walks
    d = true + noise[0] - noise[1]
    t = d.mean(axis=1) / (d.std(axis=1, ddof=1) / math.sqrt(n))
    return float(np.mean(np.abs(t) > stats.t.ppf(1 - ALPHA / 2, n - 1)))


def build_report(rows, runs=RUNS):
    rng = np.random.RandomState(SEED)
    out = ["", "## Simulated power for I against A (rough planning aid, not a result)", "",
           "%d simulated studies per cell, seed %d. A difference of 0 cm shows the rate of false"
           % (runs, SEED), "alarms, which should be near %d%%." % round(ALPHA * 100), ""]
    for name, data in (("26 walks of the main analysis", main_set(rows)),
                       ("29 filmed walks", rows)):
        noise_sd = walk_sd(data)
        between_sd = person_sd(data, noise_sd)
        out += ["Spread from the %s: %.1f cm between people, %.1f cm between walks."
                % (name, between_sd, noise_sd), ""]
        if between_sd == 0:
            out += ["0 cm does not mean that people react alike: five people are too few to see a",
                    "spread beyond the noise between walks, so this table is optimistic.", ""]
        out += ["| walks per message | true difference | "
                + " | ".join("%d people" % n for n in PARTICIPANTS) + " |",
                "|" + "---|" * (2 + len(PARTICIPANTS))]
        for walks in WALKS_PER_MESSAGE:
            for diff in TRUE_DIFFERENCES_CM:
                cells = [power(n, diff, between_sd, noise_sd, walks, rng, runs)
                         for n in PARTICIPANTS]
                out.append("| %d | %d cm | " % (walks, diff)
                           + " | ".join("%.0f%%" % (100 * c) for c in cells) + " |")
        out.append("")
    return "\n".join(out)


def main():
    from analyse import SUMMARY

    text = build_report(load())
    print(text)
    # analyse.py rewrites summary.md; run_all.py calls this afterwards.
    with open(str(SUMMARY), "a", encoding="utf-8") as handle:
        handle.write(text)


if __name__ == "__main__":
    main()
