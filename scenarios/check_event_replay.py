"""Check the archived report inputs and inject two legal-token event faults per run."""
from collections import Counter
import csv
import io
import hashlib
import json
from pathlib import Path
import zipfile

from report_longitudinal import replay
from trace_intake import TraceError

ROOT = Path(__file__).resolve().parents[1]
# Frozen inventory: run counts in summary mappings, including repeated trials.
ARCHIVES = {
    "integrated": 70, "curved": 44, "independent_aeb": 64, "aeb_gap": 64,
    "aeb_closing": 80, "brake_onset": 42, "runtime": 112, "lqr_runtime": 92,
    "lqr_speed": 64, "offset_check": 8,
}
# As in report_lqr_speed.audit, the parent report checks these three extra metrics.
SPEED_EXTRAS = {"first_path_exit_s", "path_abs_p95_m", "steer_rate_peak_per_s"}


def input_digest(source):
    """Fingerprint only the summary run entries and the CSVs they reference."""
    with zipfile.ZipFile(source) as archive:
        names = archive.namelist()
        if len(set(names)) != len(names):
            raise ValueError("Duplicate ZIP member")
        records = []
        for name in sorted(n for n in names if n.endswith("/summary.json")):
            data = json.loads(archive.read(name))
            for key, run in sorted(data.get("runs", {}).items()):
                location = name.rsplit("/", 1)[0] + "/" + key + ".csv"
                samples = archive.read(location).replace(b"\r\n", b"\n")
                records.append((location, run, hashlib.sha256(samples).hexdigest()))
    content = json.dumps(records, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(content.encode("utf-8")).hexdigest()


def verify_frozen(group, source, manifest):
    if input_digest(source) != manifest[group]:
        raise ValueError("Frozen replay inputs changed: " + group)


class TextTrace:
    """Use the same replay entry point on a private in-memory copy."""

    def __init__(self, text):
        self.text = text

    def open(self, **kwargs):
        return io.StringIO(self.text, newline="")


def archived_runs(root, group, reverse=False, manifest=None):
    archive = root / "docs" / (group + "_traces.zip")
    if manifest is not None:
        archive = io.BytesIO(archive.read_bytes())
        verify_frozen(group, archive, manifest)
    with zipfile.ZipFile(archive) as source:
        summaries = sorted((x for x in source.namelist() if x.endswith("/summary.json")),
                           reverse=reverse)
        count = 0
        for path in summaries:
            summary = json.loads(source.read(path))
            for key, run in sorted(summary.get("runs", {}).items(), reverse=reverse):
                if group == "lqr_speed":
                    run = dict(run, metrics={k: v for k, v in run["metrics"].items()
                                             if k not in SPEED_EXTRAS})
                csv_name = path.rsplit("/", 1)[0] + "/" + key + ".csv"
                count += 1
                yield source.read(csv_name).decode("utf-8-sig"), run
        if count != ARCHIVES[group]:
            raise ValueError("Frozen archive run count changed: " + group)


def event_faults(rows, run):
    first = next(i for i, r in enumerate(rows) if r["event_observed"] == "True")
    if first + 1 >= len(rows) or rows[first + 1]["event_observed"] != "True":
        raise ValueError("This probe requires two consecutive event samples")
    for label, index in (("later_dropout", first + 1), ("shift_with_summary", first)):
        changed = rows.copy()
        changed[index] = dict(rows[index], event_observed="False")
        data = run
        if index == first:
            shifted_time = float(rows[first + 1]["time_s"])
            data = dict(run, metrics=dict(run["metrics"], event_observed_s=shifted_time))
        stream = io.StringIO(newline="")
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(changed)
        yield label, index, stream.getvalue(), data


def check_group(group, root=ROOT, reverse=False, manifest=None):
    counts = Counter()
    for raw, run in archived_runs(root, group, reverse, manifest):
        rows = replay(TextTrace(raw), run)
        counts["records"] += 1
        counts["frames"] += len(rows)
        counts[run["metrics"]["verdict"]] += 1
        if any(a["event_observed"] == "True" and b["event_observed"] == "False"
               for a, b in zip(rows, rows[1:])):
            counts["legitimate_fall"] += 1
        for label, index, faulty, data in event_faults(rows, run):
            try:
                replay(TextTrace(faulty), data)
            except TraceError as error:
                if (error.code, error.row, error.field) != ("event_mismatch", index, "event_observed"):
                    raise
                counts[label] += 1
            else:
                raise AssertionError("An injected event fault reached the score")
        if replay(TextTrace(raw), run) != rows:
            raise AssertionError("Restored replay changed")
        counts["restored"] += 1
    return counts


def main():
    total = Counter()
    manifest = json.loads((ROOT / "docs/trace_input_digests.json").read_bytes())
    if set(manifest) != set(ARCHIVES):
        raise ValueError("Archive inventory changed")
    for group in ARCHIVES:
        total.update(check_group(group, manifest=manifest))
    expected = {"records": 640, "frames": 153520, "pass": 442, "fail": 189, "invalid": 9,
                "legitimate_fall": 27, "later_dropout": 640, "shift_with_summary": 640,
                "restored": 640}
    if dict(total) != expected:
        raise AssertionError(f"Unexpected aggregate totals: {dict(total)}")
    print(json.dumps(total, sort_keys=True))


if __name__ == "__main__":
    main()
