"""Apply the original review rule to independent and matched speed windows."""
import argparse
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


def summarize(path=HERE/"full_windows.csv", anchor="xy_50ms"):
    with (HERE/"pairs.csv").open() as stream:
        source = {f'{r["recording"]}#{r["event"]}': r for r in csv.DictReader(stream)}
    sensitive = json.loads((HERE/"results.json").read_text())["heldout"]["sometimes"]
    counts = {}
    changed = []
    changes_by_step = []
    seen = set()
    with path.open() as stream:
        for r in csv.DictReader(stream):
            if r["anchor"] != anchor:
                continue
            pair, method = r["pair"], r["method"]
            if (pair, method) in seen:
                raise ValueError("Unexpected measurement")
            seen.add((pair, method))
            s = source[pair]
            original = review(s, r["pair_peak_mps"])
            if original != bool(int(s["review_"+method])):
                raise ValueError("Original review differs from baseline")
            fixed_vehicle = review(s, r["same_vehicle_peak_mps"])
            matched = review(s, r["same_window_mps"])
            for step, before, after in (("vehicle", original, fixed_vehicle),
                                        ("window", fixed_vehicle, matched)):
                if before != after:
                    changes_by_step.append(dict(pair=pair, method=method, step=step, before=before, after=after))
            if matched is not None and matched != original:
                changed.append(dict(pair=pair, method=method, original=original, matched=matched))
            for group in (s["cohort"], "all", "sensitive" if pair in sensitive else "remaining"):
                c = counts.setdefault(group, {}).setdefault(method, Counter())
                c.update(dict(pairs=1, no_speed=int(not r["same_window_mps"]), original=int(original),
                              fixed_vehicle=int(fixed_vehicle is True), vehicle_unknown=int(fixed_vehicle is None),
                              matched=int(matched is True), unknown=int(matched is None),
                              gained=int(matched is True and not original), lost=int(matched is False and original)))
    if seen != {(key, m) for key in source for m in METHODS}:
        raise ValueError("Incomplete set of pairs")
    return dict(counts=counts, changed=changed, changes_by_step=changes_by_step)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compare-anchors", action="store_true")
    args = parser.parse_args()
    result = ({anchor: summarize(HERE/"full_anchors.csv", anchor) for anchor in METHODS}
              if args.compare_anchors else summarize())
    print(json.dumps(result, indent=2))
