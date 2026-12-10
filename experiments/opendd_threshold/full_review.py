"""Apply the original review rule to independent and matched speed windows."""
import csv
import json
from collections import Counter
from pathlib import Path

from prepare import METHODS

HERE = Path(__file__).resolve().parent


def review(source, drop):
    if source["different_approaches"] == "0":
        return False
    if source["short_gap"] == "1":
        return True
    return float(drop) >= 1 if drop else None


def summarize():
    with (HERE/"pairs.csv").open() as stream:
        source = {f'{r["recording"]}#{r["event"]}': r for r in csv.DictReader(stream)}
    sensitive = json.loads((HERE/"results.json").read_text())["heldout"]["sometimes"]
    counts = {}
    changed = []
    seen = set()
    with (HERE/"full_windows.csv").open() as stream:
        for r in csv.DictReader(stream):
            pair, method = r["pair"], r["method"]
            if (pair, method) in seen or r["anchor"] != "xy_50ms":
                raise ValueError("Unexpected measurement")
            seen.add((pair, method))
            s = source[pair]
            original = review(s, r["pair_peak_mps"])
            if original != bool(int(s["review_"+method])):
                raise ValueError("Original review differs from baseline")
            matched = review(s, r["same_window_mps"])
            if matched is not None and matched != original:
                changed.append(dict(pair=pair, method=method, original=original, matched=matched))
            for group in (s["cohort"], "all", "sensitive" if pair in sensitive else "remaining"):
                c = counts.setdefault(group, {}).setdefault(method, Counter())
                c.update(dict(pairs=1, no_speed=int(not r["same_window_mps"]), original=int(original),
                              matched=int(matched is True), unknown=int(matched is None),
                              gained=int(matched is True and not original), lost=int(matched is False and original)))
    if seen != {(key, m) for key in source for m in METHODS}:
        raise ValueError("Incomplete set of pairs")
    return dict(counts=counts, changed=changed)


if __name__ == "__main__":
    print(json.dumps(summarize(), indent=2))
