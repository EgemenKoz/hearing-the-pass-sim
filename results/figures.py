"""Draw the first-move figure and the item-means figure into results/figures/."""
import csv
import statistics

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from analyse import CONDITIONS, HERE, describe, load, main_set  # noqa: E402

FIGURES = HERE / "figures"
ITEMS = HERE / "item_means.csv"
NAMES = {"P": "P: presence", "I": "I: intent", "A": "A: action"}
STYLE = {"P": ("#257de0", "o"), "I": ("#f47230", "s"), "A": ("#00b894", "^")}


def clean(ax):
    ax.tick_params(axis="y", length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)


def save(fig, name):
    FIGURES.mkdir(exist_ok=True)
    fig.savefig(str(FIGURES / (name + ".png")), dpi=200)
    # No creation date, so that a rerun does not change the file.
    fig.savefig(str(FIGURES / (name + ".pdf")), metadata={"CreationDate": None})
    plt.close(fig)


def first_move(rows):
    desc = describe(rows)
    fig, ax = plt.subplots(figsize=(7.5, 3.0))
    for level, cond in enumerate(CONDITIONS):
        colour, marker = STYLE[cond]
        walks = sorted((r for r in rows if r["condition"] == cond and r["latency_s"] is not None),
                       key=lambda r: r["latency_s"])
        last = []  # last time used on each vertical offset, so that points do not overlap
        for walk in walks:
            time = walk["latency_s"]
            slot = next((i for i, t in enumerate(last) if time - t >= 0.15), len(last))
            last[slot:slot + 1] = [time]
            offset = (0, 0.2, -0.2, 0.34)[slot]
            ax.plot(time, level + offset, marker, ms=6, mec=colour, mew=1.3,
                    mfc="white" if walk["first_move"] == "wrong" else colour)
        median = statistics.median(w["latency_s"] for w in walks)
        ax.plot([median, median], [level - 0.4, level + 0.4], color="black", lw=1.6)
        ax.text(median + 0.07, level - 0.3, "median %.2f s" % median, fontsize=8)
    labels = ["%s\nexpected %d, wrong %d, none %d" %
              (NAMES[c], desc[c]["expected"], desc[c]["wrong"], desc[c]["none"])
              for c in CONDITIONS]
    ax.set_yticks(range(len(CONDITIONS)))
    ax.set_yticklabels(labels, fontsize=8)
    ax.set_ylim(2.55, -0.55)
    ax.set_xlim(0, 7.2)
    ax.set_xlabel("Time of the first move after message onset (s)")
    ax.set_title("First move per walk (%d walks; hollow marker = wrong direction)" % len(rows),
                 fontsize=10)
    clean(ax)
    fig.tight_layout()
    save(fig, "first_move")


def item_means():
    with open(str(ITEMS), newline="", encoding="utf-8") as handle:
        data = list(csv.DictReader(handle))
    items = list(dict.fromkeys(r["item"] for r in data))
    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    for k, cond in enumerate(CONDITIONS):
        colour, marker = STYLE[cond]
        values = {r["item"]: float(r["mean"]) for r in data if r["condition"] == cond}
        ys = [i + (k - 1) * 0.26 for i in range(len(items))]
        ax.plot([values[i] for i in items], ys, marker, ms=6, color=colour, ls="",
                label=NAMES[cond])
        for item, y in zip(items, ys):
            ax.text(values[item] + 0.12, y, "%.2f" % values[item], va="center", fontsize=7)
    ax.set_yticks(range(len(items)))
    ax.set_yticklabels(items, fontsize=8)
    ax.set_ylim(len(items) - 0.5, -0.5)
    ax.set_xlim(1, 7)
    ax.grid(axis="x", color="#dddddd", lw=0.5)
    ax.set_axisbelow(True)
    ax.set_xlabel("Mean rating (1 = strongly disagree, 7 = strongly agree), n = 6")
    ax.legend(loc="lower center", bbox_to_anchor=(0.4, 1.0), ncol=3, frameon=False, fontsize=8)
    clean(ax)
    fig.tight_layout()
    save(fig, "item_means")


def main():
    first_move(main_set(load()))
    item_means()
    print("wrote figures to %s" % FIGURES.name)


if __name__ == "__main__":
    main()
