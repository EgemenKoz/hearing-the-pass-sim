"""Build results/walks.csv from the "Every walk" table in video-analysis/REPORT.md."""
import csv
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPORT = HERE.parent / "video-analysis" / "REPORT.md"
OUT = HERE / "walks.csv"

# Walks the report leaves out of its main analysis. Reasons follow "Data issues and deviations".
EXCLUDED = {
    "4471": "robot came on the side the person was told to move to (route wrong or messages swapped)",
    "4472": "robot started right and drifted left without overtaking (route wrong or messages swapped)",
    "4493": "robot hidden behind the participant, so its passing side is unclear",
}
FIELDS = ["video", "participant", "condition", "condition_side", "robot_side", "peak_d_cm",
          "first_move", "latency_s", "source_mark", "in_main_analysis", "exclusion_reason"]
MARKS = "\u26a0\u00b9"  # warning sign and superscript one


def parse(text):
    """Return one dict per walk row of the table."""
    section = text.split("### Every walk", 1)[1].split("\n#", 1)[0]
    rows = []
    for line in section.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) != 7 or not re.fullmatch(r"\d{4}", cells[0]):
            continue
        video, participant, condition, side, peak, first, latency = cells
        rows.append({
            "video": video,
            "participant": participant,
            "condition": condition[0],
            "condition_side": condition[2:],
            "robot_side": side.strip(MARKS + " "),
            "peak_d_cm": int(peak.replace("\u2212", "-")),
            "first_move": first.strip(MARKS + " "),
            "latency_s": "" if latency == "\u2013" else float(latency),
            "source_mark": "".join(m for m in MARKS if m in side + first),
            "in_main_analysis": "no" if video in EXCLUDED else "yes",
            "exclusion_reason": EXCLUDED.get(video, ""),
        })
    return rows


def write(path=OUT):
    rows = parse(REPORT.read_text(encoding="utf-8"))
    with open(str(path), "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    return rows


if __name__ == "__main__":
    print("wrote %d walks to %s" % (len(write()), OUT.name))
