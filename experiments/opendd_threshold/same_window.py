"""Re-evaluate three speed signals on the same vehicle and exact one-second interval."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from audit_speed_source import position_speed_segments
from case_gallery import split_gaps
from mine import ROOT, find_visits, mine, read_frames, speed_drop
from prepare import METHODS

HERE = Path(__file__).resolve().parent


def plot_example(signals, obj, start, end, rows, output):
    fig, (ax, bars) = plt.subplots(1, 2, figsize=(10.5, 4), layout="constrained")
    colors = ("#15496a", "#b95722", "#138074")
    labels = ("Database V", "Position differences", "50 ms resampling")
    values = [row["same_window_mps"] for row in rows]
    for method, color, label in zip(METHODS, colors, labels):
        for segment in signals[obj, method]:
            t, v = np.asarray(segment).T
            if t[0] <= start and t[-1] >= end:
                ax.plot(t-start, v, color=color, label=label, lw=1.6)
                ax.scatter([0, 1], np.interp([start, end], t, v), color=color, s=26)
    ax.axvspan(0, 1, color="#b4c1cc", alpha=.18)
    ax.set(xlim=(-.08, 1.25), xlabel="Seconds from shared window start", ylabel="Speed (m/s)")
    ax.legend(fontsize=8)
    patches = bars.bar(labels, values, color=colors, width=.55)
    bars.bar_label(patches, labels=[f"{v:.4f}" for v in values], padding=4)
    bars.axhline(1, ls="--", lw=1, color="#41392f", label="Review threshold")
    bars.set(ylabel="Speed decrease over the same second (m/s)", ylim=(0, 1.3))
    bars.tick_params(axis="x", labelsize=8)
    bars.legend(fontsize=8)
    fig.suptitle(f"OpenDD rdb5_379 #6  |  vehicle {obj}  |  {start:.3f} to {end:.3f} s")
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main(database, output, all_pairs=False, all_anchors=False):
    with (HERE/"pairs.csv").open() as stream:
        frozen = {f'{r["recording"]}#{r["event"]}': r for r in csv.DictReader(stream)}
    selected = frozen if all_pairs else json.loads((HERE/"results.json").read_text())["heldout"]["sometimes"]
    config = json.loads((ROOT/"zones.json").read_text(encoding="utf-8"))
    zone, rules = config["sites"]["rdb5"], config["rules"]
    gap = rules["max_frame_gap_s"]
    anchors = ("xy_50ms",) if all_pairs and not all_anchors else METHODS
    rows = []
    for rec in sorted({key.split("#")[0] for key in selected}):
        _, frames, classes = read_frames(database, rec)
        for event in mine(frames, find_visits(frames, classes, zone, gap), rules):
            key = f'{rec}#{event["id"]}'
            if key not in selected:
                continue
            peaks, signals = {}, {}
            for role in ("first", "second"):
                obj = event[role]
                track = [(t, frame[obj]) for t, frame in frames.items() if obj in frame]
                end, gate = event[role+"_enter"], event[role+"_gate_s"]
                start = (end if gate is None else gate) - rules["speed"]["pre_gate_s"]
                xy = [(t, p[0], p[1]) for t, p in track]
                native = [(t, p[5]) for t, p in track if start <= t <= end and p[5] is not None and math.isfinite(p[5])]
                for method in METHODS:
                    segments = (split_gaps(native, gap) if method == "V" else
                                list(position_speed_segments(xy, start, end, rules, method == "xy_50ms")))
                    signals[obj, method] = segments
                    candidates = [speed_drop(s, 1.0, gap) for s in segments]
                    peaks[obj, method] = max((p for p in candidates if p), key=lambda p:p["drop_mps"], default=None)
            winners = {}
            for method in METHODS:
                winners[method] = max((obj for obj in (event["first"],event["second"]) if peaks[obj, method]),
                                      key=lambda obj:peaks[obj,method]["drop_mps"])
                assert abs(peaks[winners[method],method]["drop_mps"] - float(frozen[key][method])) < 1e-9
            for anchor in anchors:
                obj = winners[anchor]
                window = peaks[obj, anchor]
                a, b = window["start_s"], window["end_s"]
                for method in METHODS:
                    shared = None
                    for segment in signals[obj, method]:
                        if segment[0][0] <= a and b <= segment[-1][0]:
                            t, v = np.asarray(segment).T
                            va, vb = np.interp([a,b], t, v)
                            shared = max(0., float(va-vb))
                            break
                    if anchor == method:
                        assert shared is not None and abs(shared-window["drop_mps"]) < 1e-9
                    peak = peaks[obj,method]
                    rows.append(dict(pair=key, anchor=anchor, vehicle=obj, start_s=a, end_s=b,
                                     method=method, same_window_mps=shared,
                                     same_vehicle_peak_mps=peak["drop_mps"] if peak else None,
                                     pair_peak_mps=peaks[winners[method],method]["drop_mps"]))
                if not all_pairs and key == "rdb5_379#6" and anchor == "xy_50ms":
                    plot_example(signals, obj, a, b, rows[-3:], output.with_suffix(".png"))
    assert len(rows) == len(anchors)*len(METHODS)*len(selected)
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("database", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--all-pairs", action="store_true",
                        help="Score the 50 ms reference window for every archived pair in all three cohorts")
    parser.add_argument("--all-anchors", action="store_true",
                        help="With --all-pairs, also score windows chosen by the other two methods")
    args = parser.parse_args()
    main(args.database, args.output, args.all_pairs, args.all_anchors)
