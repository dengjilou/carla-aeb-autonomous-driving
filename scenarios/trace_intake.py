"""Input contract of the 50 ms CARLA/SUMO longitudinal recorder."""
import csv
import math

BASE_NUMBERS = (
    "time_s", "ego_speed_mps", "lead_speed_mps", "gap_m", "longitudinal_m",
    "lateral_clearance_m", "aeb_brake", "cross_track_m", "throttle", "brake",
    "latched_brake",
)
EXTRA_NUMBERS = (
    "path_error_m", "heading_error_rad", "ego_yaw_rad", "lead_path_error_m",
    "path_gap_m", "path_distance_m", "chord_gap_m", "steer", "target_speed_mps",
)
KINDS = {"follow", "slowdown", "cutin", "cutout", "hard_brake", "adjacent"}
REQUIRED = set(BASE_NUMBERS) | {"frame", "event_observed", "lead_id", "target_id", "sumo_background"}
TIME_TOLERANCE_S = 1e-8


class TraceError(ValueError):
    """A malformed input, with a zero-based data row where available."""

    def __init__(self, code, row, field):
        self.code = code
        self.row = row
        self.field = field
        super().__init__(f"trace_input: {code} row={row} field={field}")


def number(value, index, field):
    try:
        result = float(value)
    except (ValueError, TypeError, OverflowError) as exc:
        raise TraceError("numeric", index, field) from exc
    if not math.isfinite(result):
        raise TraceError("nonfinite", index, field)
    return result


def integer(value, index, field):
    try:
        return int(value)
    except (ValueError, TypeError) as exc:
        raise TraceError("integer", index, field) from exc


def expected_event(kind, active, selected, lead_speed, reference_speed, clearance):
    """Check the recorder's instantaneous flag, including a return to False."""
    if not active:
        return False
    if kind == "follow":
        return selected and abs(lead_speed - reference_speed) < 1
    if kind == "slowdown":
        return lead_speed < reference_speed - 1
    if kind == "cutin":
        return clearance <= 0
    if kind == "cutout":
        return clearance > 0 and not selected
    if kind in ("hard_brake", "adjacent"):
        return lead_speed < 1
    raise TraceError("config", None, "kind")


def read_trace(stream, config):
    """Validate one stream before scoring and return the original cell strings."""
    kind = config.get("kind")
    if kind not in KINDS:
        raise TraceError("config", None, "kind")
    step = number(config.get("step_s"), None, "step_s")
    duration = number(config.get("duration_s"), None, "duration_s")
    trigger = number(config.get("trigger_s"), None, "trigger_s")
    reference = number(config.get("lead_speed_mps"), None, "lead_speed_mps")
    if step != 0.05 or duration <= 0 or not 0 <= trigger < duration:
        raise TraceError("config", None, "time")
    expected = duration / step
    if not math.isfinite(expected) or abs(expected - round(expected)) > 1e-6 or round(expected) < 2:
        raise TraceError("config", None, "duration_s")

    reader = csv.DictReader(stream, strict=True)
    try:
        header = reader.fieldnames or []
        if len(header) != len(set(header)) or not REQUIRED.issubset(header):
            raise TraceError("schema", None, "header")
        if ("path_error_m" in header) != ("heading_error_rad" in header):
            raise TraceError("schema", None, "path")
        route = {"ego_yaw_rad", "lead_path_error_m", "path_gap_m", "path_distance_m"}
        if config.get("curved") and not route.issubset(header):
            raise TraceError("schema", None, "curved")
        rows = list(reader)
    except csv.Error as exc:
        raise TraceError("schema", None, "csv") from exc
    if len(rows) != round(expected):
        raise TraceError("count", None, "rows")
    fields = BASE_NUMBERS + tuple(k for k in EXTRA_NUMBERS if k in header)
    for index, row in enumerate(rows):
        if None in row or None in row.values():
            raise TraceError("schema", index, "width")
        frame = integer(row["frame"], index, "frame")
        if index == 0:
            first_frame = frame
        if frame != first_frame + index:
            raise TraceError("frame_sequence", index, "frame")
        values = {k: number(row[k], index, k) for k in fields}
        # The recorder compares tick * step before rounding time_s for CSV export.
        t = index * step
        if abs(values["time_s"] - t) > TIME_TOLERANCE_S:
            raise TraceError("time_grid", index, "time_s")
        lead = integer(row["lead_id"], index, "lead_id")
        target = integer(row["target_id"], index, "target_id") if row["target_id"] else None
        integer(row["sumo_background"], index, "sumo_background")
        token = row["event_observed"]
        if token not in ("True", "False"):
            raise TraceError("bool_token", index, "event_observed")
        observed = expected_event(kind, t > trigger, target == lead,
                                  values["lead_speed_mps"], reference, values["lateral_clearance_m"])
        if (token == "True") != observed:
            raise TraceError("event_mismatch", index, "event_observed")
    return rows
