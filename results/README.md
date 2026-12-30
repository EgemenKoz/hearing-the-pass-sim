# Movement results

This folder rebuilds the movement results of the pilot from the public table
"Every walk" in `video-analysis/REPORT.md`. No videos or photos are needed.

## Run

From the repository root (Python 3.8 or newer):

    python -m pip install -r results/requirements.txt
    python results/run_all.py
    python -m pytest tests/test_results.py

## Files

| File | Content |
|---|---|
| `make_walks.py` | reads the report table and writes `walks.csv` |
| `walks.csv` (generated, not in git) | 29 filmed walks; `in_main_analysis` marks the three walks left out |
| `item_means.csv` | group means of the six rating items per message (copied from Table 5 of the written report) |
| `analyse.py` | descriptive table, tests, effect sizes, planning aid; writes `summary.md` (generated, not in git) |
| `sample_size.py` | simulated power for 24, 36, 48 and 60 participants; adds it to `summary.md` |
| `figures.py` | writes the two figures into `figures/` (generated, not in git) |

## Limits

* One A walk of participant S3 was never filmed. There is no row for it and no value is filled in.
* The main analysis leaves out the A walks 4471, 4472 and 4493. S1 then has no A walk, so the
  tests use five participants. `summary.md` also gives the version with all 29 walks.
* The table holds whole centimetres. The A mean of the main analysis is 34.4 cm here, while the
  report gives 35 cm, computed from unrounded values.
* The video processing and the individual questionnaire answers are not part of this folder,
  so `walks.csv` and `item_means.csv` can be checked against the reports but not recomputed
  from raw data.
* The Wilcoxon p values are exact (all sign patterns listed), so they do not depend on the
  SciPy version.
* The planning numbers rest on a standard deviation from five or six people. Use them only as a
  rough guide.
