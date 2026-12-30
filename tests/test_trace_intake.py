"""Regression tests for the shared report entry point, with aggregate-only output."""
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scenarios"))
import report_longitudinal
from check_event_replay import input_digest, verify_frozen
from report_aeb_gap import audit_run
from trace_intake import TraceError, expected_event, read_trace


class EventRuleTests(unittest.TestCase):
    def test_exact_boundaries(self):
        # kind, active, lead selected, lead speed, reference speed, clearance, flag
        probes = [
            ("cutin", False, True, 8, 8, -1, False),
            ("cutin", True, False, 8, 8, 0, True),
            ("cutin", True, True, 8, 8, 0.001, False),
            ("cutout", True, False, 8, 8, 0, False),
            ("cutout", True, False, 8, 8, 0.001, True),
            ("cutout", True, True, 8, 8, 0.001, False),
            ("follow", True, False, 8, 8, -1, False),
            ("follow", True, True, 7, 8, -1, False),
            ("follow", True, True, 8.999, 8, -1, True),
            ("slowdown", True, True, 7, 8, -1, False),
            ("slowdown", True, True, 6.999, 8, -1, True),
            ("hard_brake", True, True, 1, 8, -1, False),
            ("adjacent", True, False, 0.999, 8, 2, True),
        ]
        for *inputs, result in probes:
            with self.subTest(inputs=inputs):
                self.assertEqual(expected_event(*inputs), result)


def encode(rows):
    out = io.StringIO(newline="")
    writer = csv.DictWriter(out, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    return out.getvalue()


class ReportIntakeTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        self.trace = self.folder / "sample.csv"
        with zipfile.ZipFile(ROOT / "docs/independent_aeb_traces.zip") as archive:
            runs = json.loads(archive.read("a/summary.json"))["runs"]
            key, self.run_data = next((key, run) for key, run in runs.items()
                                      if run["config"]["kind"] == "cutin")
            self.original = archive.read("a/" + key + ".csv")
        self.rows = list(csv.DictReader(io.StringIO(self.original.decode("utf-8"))))
        self.first = next(i for i, r in enumerate(self.rows) if r["event_observed"] == "True")

    def rejected(self, code, index):
        self.trace.write_bytes(encode(self.rows).encode("utf-8"))
        with patch.object(report_longitudinal, "evaluate", wraps=report_longitudinal.evaluate) as scorer:
            with self.assertRaises(TraceError) as cx:
                audit_run(self.folder, "sample", self.run_data)
            scorer.assert_not_called()
        self.assertEqual((cx.exception.code, cx.exception.row), (code, index))

    def test_corrupt_later_event_then_restore(self):
        self.trace.write_bytes(self.original)
        baseline = audit_run(self.folder, "sample", self.run_data)
        self.assertEqual(self.rows[self.first + 1]["event_observed"], "True")
        self.rows[self.first + 1]["event_observed"] = "False"
        self.rejected("event_mismatch", self.first + 1)
        self.trace.write_bytes(self.original)
        self.assertEqual(audit_run(self.folder, "sample", self.run_data), baseline)

    def test_synchronized_bad_event_and_summary(self):
        self.rows[self.first]["event_observed"] = "False"
        self.run_data["metrics"]["event_observed_s"] = float(self.rows[self.first + 1]["time_s"])
        self.rejected("event_mismatch", self.first)

    def test_structural_faults_rejected_before_metrics(self):
        for field, value, code in (
            ("frame", self.rows[0]["frame"], "frame_sequence"),
            ("time_s", "0.06", "time_grid"),
            ("throttle", "NaN", "nonfinite"),
            ("event_observed", "UNKNOWN", "bool_token"),
        ):
            with self.subTest(field=field):
                original = self.rows[1][field]
                self.rows[1][field] = value
                self.rejected(code, 1)
                self.rows[1][field] = original

    def test_frame_origin_is_arbitrary(self):
        for row in self.rows:
            row["frame"] = str(int(row["frame"]) + 100)
        self.trace.write_bytes(encode(self.rows).encode("utf-8"))
        self.assertEqual(report_longitudinal.replay(self.trace, self.run_data), self.rows)

    def test_summary_mismatch_still_reaches_original_metric_check(self):
        self.trace.write_bytes(self.original)
        self.run_data["metrics"]["event_observed_s"] = -1
        with self.assertRaisesRegex(ValueError, "Trace and summary disagree"):
            report_longitudinal.replay(self.trace, self.run_data)

    def test_frozen_input_comparison(self):
        def package(raw, summary, reverse=False):
            buffer = io.BytesIO()
            members = [("a/sample.csv", raw), ("a/summary.json", json.dumps(summary))]
            with zipfile.ZipFile(buffer, "w") as z:
                for name, body in reversed(members) if reverse else members:
                    z.writestr(name, body)
            return buffer

        data = {"runs": {"sample": self.run_data}}
        baseline = package(self.original, data)
        manifest = {"example": input_digest(baseline)}
        normal = self.original.replace(b"\r\n", b"\n")
        verify_frozen("example", package(normal, data, True), manifest)
        # Change consistent fields together. The per-frame gate cannot see the common error.
        self.rows[self.first]["lateral_clearance_m"] = "0.001"
        self.rows[self.first]["event_observed"] = "False"
        self.run_data["metrics"]["event_observed_s"] = float(self.rows[self.first + 1]["time_s"])
        changed = encode(self.rows)
        self.trace.write_bytes(changed.encode())
        audit_run(self.folder, "sample", self.run_data)
        with self.assertRaisesRegex(ValueError, "Frozen replay inputs changed"):
            verify_frozen("example", package(changed, data), manifest)

    def test_malformed_header_and_time_grid(self):
        config = self.run_data["config"]
        for bad in ("", "time_s,time_s\n0,0", encode(self.rows[:-1])):
            with self.assertRaises(TraceError):
                read_trace(io.StringIO(bad), config)
        self.rows[1]["time_s"] = "0.050000001"
        self.assertEqual(read_trace(io.StringIO(encode(self.rows)), config), self.rows)
        self.rows[1]["time_s"] = "0.050000020"
        self.rejected("time_grid", 1)


if __name__ == "__main__":
    unittest.main()
