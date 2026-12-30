"""Checks that the scripts in results/ reproduce the movement numbers of the report."""
import csv
import os
import sys

import pytest

RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results")
sys.path.insert(0, RESULTS)

import analyse  # noqa: E402
import make_walks  # noqa: E402


@pytest.fixture(scope="module")
def rows():
    make_walks.write()          # walks.csv is generated and git-ignored
    return analyse.load()


@pytest.fixture
def scipy_needed():
    pytest.importorskip("scipy")


def test_rows_and_exclusions(rows):
    assert len(rows) == 29
    assert len({r["video"] for r in rows}) == 29
    excluded = [r for r in rows if r["in_main_analysis"] == "no"]
    assert [r["video"] for r in excluded] == ["4471", "4472", "4493"]
    assert all(r["condition"] == "A" and r["exclusion_reason"] for r in excluded)
    assert len(analyse.main_set(rows)) == 26
    # The second A walk of S3 was never filmed and must not appear.
    assert sum(r["participant"] == "S3" and r["condition"] == "A" for r in rows) == 1


def test_descriptive_numbers(rows):
    desc = analyse.describe(analyse.main_set(rows))
    assert round(desc["P"]["mean_peak"]) == 20
    assert round(desc["I"]["mean_peak"]) == 32
    # The report says 35 (unrounded data); the whole-cm table gives 34.4.
    assert desc["A"]["mean_peak"] == pytest.approx(34.4, abs=0.05)
    assert [desc[c]["median_latency"] for c in "PIA"] == pytest.approx([2.65, 2.4, 2.2])
    counts = [(desc[c]["expected"], desc[c]["wrong"], desc[c]["none"]) for c in "PIA"]
    assert counts == [(5, 1, 0), (9, 2, 1), (6, 0, 2)]
    assert analyse.describe(rows)["A"]["mean_peak"] == pytest.approx(10.7, abs=0.05)


def test_main_analysis_tests(rows, scipy_needed):
    means = analyse.participant_means(analyse.main_set(rows))
    f = analyse.friedman(means)
    assert f["n"] == 5
    assert f["chi2"] == pytest.approx(3.6, abs=0.05)
    assert f["p"] == pytest.approx(0.17, abs=0.005)
    assert f["kendall_w"] == pytest.approx(0.36, abs=0.005)
    pair = analyse.paired(means, "I", "A")
    assert pair["mean"] == pytest.approx(-8, abs=0.5)
    assert pair["ci_low"] == pytest.approx(-27, abs=1)
    assert pair["ci_high"] == pytest.approx(10, abs=1)
    assert pair["w"] == 4
    assert pair["p"] == pytest.approx(0.44, abs=0.005)


def test_all_walks_tests(rows, scipy_needed):
    means = analyse.participant_means(rows)
    f = analyse.friedman(means)
    assert f["n"] == 6
    assert f["chi2"] == pytest.approx(1.0, abs=0.05)
    assert f["p"] == pytest.approx(0.61, abs=0.005)
    assert analyse.paired(means, "I", "A")["mean"] == pytest.approx(17.5, abs=0.5)


def test_item_means_file():
    with open(os.path.join(RESULTS, "item_means.csv"), newline="", encoding="utf-8") as handle:
        data = list(csv.DictReader(handle))
    assert len(data) == 18
    assert len({(r["item"], r["condition"]) for r in data}) == 18
    assert all(1 <= float(r["mean"]) <= 7 for r in data)


def test_planning_grows_for_smaller_differences(scipy_needed):
    needed = [analyse.participants_needed(d, 20.0) for d in (10, 15, 20)]
    assert needed == sorted(needed, reverse=True)
    # Textbook value for a paired t-test with dz = 0.5, alpha .05, power .80.
    assert analyse.participants_needed(10, 20.0) == 34


def test_figures(rows, tmp_path, monkeypatch):
    pytest.importorskip("matplotlib")
    import figures

    monkeypatch.setattr(figures, "FIGURES", tmp_path)
    figures.main()
    names = sorted(p.name for p in tmp_path.iterdir())
    assert names == ["first_move.pdf", "first_move.png", "item_means.pdf", "item_means.png"]


def test_simulated_power_matches_the_formula(scipy_needed):
    np = pytest.importorskip("numpy")
    from scipy import stats
    import sample_size

    rng = np.random.RandomState(1)
    # variance of a person's difference: 12^2 + 2 * 16^2 / 2 = 20^2, so dz = 0.5
    got = sample_size.power(34, 10, 12.0, 16.0, 2, rng)
    exact = stats.ncf.sf(stats.f.ppf(0.95, 1, 33), 1, 33, 34 * 0.5 ** 2)
    assert got == pytest.approx(exact, abs=0.015)
    assert sample_size.power(24, 0, 12.0, 16.0, 2, rng) == pytest.approx(0.05, abs=0.01)


def test_spreads_recover_known_values():
    pytest.importorskip("numpy")
    import sample_size

    rows = [{"participant": p, "condition": c, "peak_d_cm": base + step}
            for p, diff in (("A", 0.0), ("B", 40.0))
            for c, base in (("P", 0.0), ("I", diff), ("A", 0.0)) for step in (-3.0, 3.0)]
    noise = sample_size.walk_sd(rows)
    assert noise == pytest.approx(18 ** 0.5)                    # each pair is 6 apart
    assert sample_size.person_sd(rows, noise) == pytest.approx((800 - 18) ** 0.5)
