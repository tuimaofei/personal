"""Analyze an immutable dual-IMU raw CSV and write a sibling JSON report."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from dual_imu_schema import COUNTER_COLUMNS, CSV_HEADER, FLOAT_COUNT


def metric_summary(values):
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return {"p50": None, "p95": None, "max": None}
    return {
        "p50": float(np.percentile(values, 50)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
    }


def _normalize_quaternions(quaternions):
    array = np.asarray(quaternions, dtype=float)
    if array.ndim != 2 or array.shape[1] != 4:
        raise ValueError("quaternions must have shape (N, 4)")
    norms = np.linalg.norm(array, axis=1)
    if np.any(norms <= 0.0) or np.any(~np.isfinite(norms)):
        raise ValueError("quaternions must be finite and non-zero")
    return array / norms[:, None]


def _quaternion_multiply(left, right):
    lw, lx, ly, lz = np.moveaxis(left, -1, 0)
    rw, rx, ry, rz = np.moveaxis(right, -1, 0)
    return np.stack(
        [
            lw * rw - lx * rx - ly * ry - lz * rz,
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
        ],
        axis=-1,
    )


def _euler_degrees(quaternions):
    q = _normalize_quaternions(quaternions)
    w, x, y, z = np.moveaxis(q, -1, 0)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(np.stack([roll, pitch, yaw], axis=1))


def _wrap_degrees(values):
    return (np.asarray(values) + 180.0) % 360.0 - 180.0


def attitude_error_series(estimated, reference, align_initial_yaw=False):
    estimated = _normalize_quaternions(estimated)
    reference = _normalize_quaternions(reference)
    if estimated.shape != reference.shape or len(estimated) == 0:
        raise ValueError("quaternion sequences must have the same non-zero length")
    if align_initial_yaw:
        initial = _euler_degrees(reference[:1])[0, 2] - _euler_degrees(estimated[:1])[0, 2]
        half = math.radians(float(initial)) / 2.0
        align = np.tile([math.cos(half), 0.0, 0.0, math.sin(half)], (len(estimated), 1))
        estimated = _normalize_quaternions(_quaternion_multiply(align, estimated))
    dot = np.clip(np.abs(np.sum(estimated * reference, axis=1)), 0.0, 1.0)
    quaternion = np.degrees(2.0 * np.arccos(dot))
    euler_error = np.abs(_wrap_degrees(_euler_degrees(estimated) - _euler_degrees(reference)))
    return quaternion, euler_error


def attitude_error_metrics(estimated, reference, align_initial_yaw=False):
    quaternion, euler = attitude_error_series(estimated, reference, align_initial_yaw)
    return {
        "quaternion_deg": metric_summary(quaternion),
        "roll_deg": metric_summary(euler[:, 0]),
        "pitch_deg": metric_summary(euler[:, 1]),
        "yaw_deg": metric_summary(euler[:, 2]),
        "yaw_basis": (
            "initial-yaw gauge aligned; not absolute yaw"
            if align_initial_yaw
            else "unaligned relative comparison; six-axis yaw is not absolute"
        ),
    }


def timing_metrics(rows):
    times = np.asarray(rows, dtype=float)[:, 0]
    differences = np.diff(times)
    positive = differences[differences > 0.0]
    nominal = float(np.median(positive)) if positive.size else None
    gap_mask = positive > (1.5 * nominal) if nominal and nominal > 0.0 else np.zeros_like(positive, bool)
    return {
        "start_time_s": float(times[0]),
        "end_time_s": float(times[-1]),
        "nominal_dt_s": nominal,
        "largest_positive_dt_s": float(np.max(positive)) if positive.size else None,
        "gap_count": int(np.count_nonzero(gap_mask)),
        "nonpositive_time_steps": int(np.count_nonzero(differences <= 0.0)),
    }


def fault_counter_deltas(rows):
    array = np.asarray(rows, dtype=float)
    result = {}
    for index, name in enumerate(COUNTER_COLUMNS, start=42):
        result[name] = int(round(float(array[-1, index] - array[0, index])))
    return result


def best_fit_installation_rotation(icm_vectors, yis_vectors):
    source = np.asarray(icm_vectors, dtype=float)
    target = np.asarray(yis_vectors, dtype=float)
    if source.shape != target.shape or source.ndim != 2 or source.shape[1] != 3:
        raise ValueError("paired gyro vectors must have matching shape (N, 3)")
    usable = (np.linalg.norm(source, axis=1) > 1e-9) & (np.linalg.norm(target, axis=1) > 1e-9)
    source, target = source[usable], target[usable]
    if len(source) < 2:
        raise ValueError("at least two non-zero paired gyro vectors are required")
    covariance = source.T @ target
    left, _, right_t = np.linalg.svd(covariance)
    rotation = right_t.T @ left.T
    if np.linalg.det(rotation) < 0.0:
        right_t[-1, :] *= -1.0
        rotation = right_t.T @ left.T
    fitted = (rotation @ source.T).T
    residual = fitted - target
    angle = math.degrees(math.acos(float(np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0))))
    axis_numerator = np.array(
        [rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0], rotation[1, 0] - rotation[0, 1]]
    )
    axis_norm = np.linalg.norm(axis_numerator)
    axis = axis_numerator / axis_norm if axis_norm > 1e-12 else np.array([1.0, 0.0, 0.0])
    return {
        "matrix": rotation.tolist(),
        "angle_deg": angle,
        "axis": axis.tolist(),
        "rms_residual": float(np.sqrt(np.mean(np.sum(residual * residual, axis=1)))),
        "pair_count": int(len(source)),
        "interpretation": "diagnostic best-fit rotation mapping ICM gyro vectors to YIS gyro vectors",
    }


def _time_aligned_gyro_pairs(array):
    """Pair bias-corrected gyros in sensor time, not telemetry row time."""
    array = np.asarray(array, dtype=float)
    icm_time = array[:, 1]
    yis_time = array[:, 2]
    icm = array[:, 6:9] - array[:, 27:30]
    yis = array[:, 12:15] - array[:, 30:33]

    order = np.argsort(yis_time)
    yis_time = yis_time[order]
    yis = yis[order]
    yis_time, unique_indices = np.unique(yis_time, return_index=True)
    yis = yis[unique_indices]
    if len(yis_time) < 2:
        raise ValueError("at least two distinct YIS timestamps are required")

    inside = (icm_time >= yis_time[0]) & (icm_time <= yis_time[-1])
    icm_time = icm_time[inside]
    icm = icm[inside]
    if len(icm) < 2:
        raise ValueError("not enough overlapping ICM/YIS timestamps")
    yis_aligned = np.column_stack(
        [np.interp(icm_time, yis_time, yis[:, axis]) for axis in range(3)]
    )
    dynamic = (np.linalg.norm(icm, axis=1) >= 10.0) & (
        np.linalg.norm(yis_aligned, axis=1) >= 10.0
    )
    return icm[dynamic], yis_aligned[dynamic]


def _status_intervals(rows):
    intervals = []
    start = None
    previous = 0
    for index, row in enumerate(rows):
        bits = int(round(row[39]))
        if bits != previous:
            if previous != 0:
                intervals.append({"status_bits": previous, "start_row": start, "end_row": index - 1,
                                  "start_time_s": rows[start][0], "end_time_s": rows[index - 1][0]})
            start = index if bits else None
            previous = bits
    if previous != 0:
        intervals.append({"status_bits": previous, "start_row": start, "end_row": len(rows) - 1,
                          "start_time_s": rows[start][0], "end_time_s": rows[-1][0]})
    return intervals


def _static_drift(rows, estimated, reference, align_initial_yaw):
    array = np.asarray(rows, dtype=float)
    static = (np.linalg.norm(array[:, 6:9], axis=1) < 1.0) & (np.linalg.norm(array[:, 12:15], axis=1) < 1.0)
    indices = np.flatnonzero(static)
    if len(indices) < 2:
        return {"static_row_count": int(len(indices)), "quaternion_error_change_deg_per_min": None}
    quaternion, _ = attitude_error_series(np.asarray(estimated)[indices], np.asarray(reference)[indices], align_initial_yaw)
    duration = array[indices[-1], 0] - array[indices[0], 0]
    drift = abs(float(quaternion[-1] - quaternion[0])) * 60.0 / duration if duration > 0.0 else None
    return {"static_row_count": int(len(indices)), "quaternion_error_change_deg_per_min": drift}


def _read_raw_csv(path):
    with Path(path).open("r", newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        header = next(reader, None)
        if header != CSV_HEADER:
            raise ValueError(f"CSV header does not exactly match the fixed {FLOAT_COUNT}-column schema")
        rows = []
        for line_number, fields in enumerate(reader, start=2):
            if len(fields) != FLOAT_COUNT:
                raise ValueError(f"line {line_number}: expected {FLOAT_COUNT} columns, got {len(fields)}")
            try:
                row = [float(field) for field in fields]
            except ValueError as error:
                raise ValueError(f"line {line_number}: non-numeric value") from error
            if not all(math.isfinite(value) for value in row):
                raise ValueError(f"line {line_number}: non-finite value")
            rows.append(row)
    if not rows:
        raise ValueError("raw CSV contains no data rows")
    return rows


def build_report(rows, align_initial_yaw=False):
    array = np.asarray(rows, dtype=float)
    reference = array[:, 15:19]
    icm_algorithm = array[:, 19:23]
    yis_algorithm = array[:, 23:27]
    reference_ok = np.linalg.norm(reference, axis=1) > 1e-9
    icm_ok = np.linalg.norm(icm_algorithm, axis=1) > 1e-9
    yis_ok = np.linalg.norm(yis_algorithm, axis=1) > 1e-9
    status = np.asarray(array[:, 39], dtype=np.int64)
    legacy_both_initialized = (status & 2) != 0
    icm_initialized = legacy_both_initialized | ((status & 16) != 0)
    yis_initialized = legacy_both_initialized | ((status & 32) != 0)
    icm_valid = icm_initialized & icm_ok
    yis_valid = yis_initialized & yis_ok
    attitude_valid = icm_valid | yis_valid
    comparison_inputs = [
        ("yis_raw_algorithm_vs_yis_reference", yis_algorithm, reference, yis_valid & reference_ok),
        ("icm_algorithm_vs_yis_reference", icm_algorithm, reference, icm_valid & reference_ok),
        ("icm_algorithm_vs_yis_raw_algorithm", icm_algorithm, yis_algorithm, icm_valid & yis_valid),
    ]
    comparisons = {}
    for name, estimated, target, valid in comparison_inputs:
        estimated = estimated[valid]
        target = target[valid]
        if len(estimated) == 0:
            comparisons[name] = {
                "available": False,
                "reason": "no rows with the required initialized finite non-zero quaternions",
            }
            continue
        metrics = attitude_error_metrics(estimated, target, align_initial_yaw)
        metrics["available"] = True
        metrics["static_drift"] = _static_drift(array[valid], estimated, target, align_initial_yaw)
        comparisons[name] = metrics
    try:
        icm_gyro, yis_gyro = _time_aligned_gyro_pairs(array)
        installation = best_fit_installation_rotation(icm_gyro, yis_gyro)
        installation["timestamp_alignment"] = "YIS gyro linearly interpolated to ICM sensor timestamps"
        installation["bias_correction"] = "reported per-sensor gyro biases subtracted"
    except ValueError as error:
        installation = {"available": False, "reason": str(error)}
    status_intervals = _status_intervals(rows)
    return {
        "schema_float_count": FLOAT_COUNT,
        "row_count": len(rows),
        "attitude_valid_row_count": int(np.count_nonzero(attitude_valid)),
        "absolute_yaw_claimed": False,
        "yaw_note": "Six-axis yaw is a free gauge; optional alignment removes only the initial yaw difference.",
        "initial_yaw_gauge_alignment": bool(align_initial_yaw),
        "comparisons": comparisons,
        "timing": timing_metrics(rows),
        "fault_counter_deltas": fault_counter_deltas(rows),
        "sample_count_deltas": {
            "icm_sample_count": int(round(array[-1, 40] - array[0, 40])),
            "yis_sample_count": int(round(array[-1, 41] - array[0, 41])),
        },
        "saturation_or_status_intervals": status_intervals,
        "status_bit_row_counts": {
            str(bit): int(np.count_nonzero(np.asarray(array[:, 39], dtype=np.int64) & (1 << bit)))
            for bit in range(32)
            if np.any(np.asarray(array[:, 39], dtype=np.int64) & (1 << bit))
        },
        "best_fit_installation_rotation": installation,
    }


def analyze_csv(raw_path, output_path=None, align_initial_yaw=False):
    raw_path = Path(raw_path)
    output_path = Path(output_path) if output_path else raw_path.with_name(f"{raw_path.stem}_analysis.json")
    if output_path.resolve() == raw_path.resolve():
        raise ValueError("analysis output must not overwrite the raw CSV")
    if output_path.parent.resolve() != raw_path.parent.resolve():
        raise ValueError("analysis output must be a sibling of the raw CSV")
    rows = _read_raw_csv(raw_path)
    report = build_report(rows, align_initial_yaw)
    with output_path.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, sort_keys=True)
        stream.write("\n")
    return output_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--align-initial-yaw", action="store_true")
    args = parser.parse_args(argv)
    try:
        output = analyze_csv(args.input, args.output, args.align_initial_yaw)
    except (FileExistsError, ValueError) as error:
        parser.error(str(error))
    print(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
