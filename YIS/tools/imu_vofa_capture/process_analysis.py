import argparse
import csv
import math
import statistics
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence


CORE_REPLAY_FIELDS = [
    "t_s",
    "acc_x",
    "acc_y",
    "acc_z",
    "gyro_x_dps",
    "gyro_y_dps",
    "gyro_z_dps",
    "yis_q0",
    "yis_q1",
    "yis_q2",
    "yis_q3",
    "att_q0",
    "att_q1",
    "att_q2",
    "att_q3",
]


EULER_REPLAY_FIELDS = [
    "t_s",
    "acc_x",
    "acc_y",
    "acc_z",
    "gyro_x_dps",
    "gyro_y_dps",
    "gyro_z_dps",
    "yis_roll",
    "yis_pitch",
    "yis_yaw",
    "att_roll",
    "att_pitch",
    "att_yaw",
]


DEBUG_FIELDS = [
    "att_yaw",
    "yis_yaw",
    "yaw_error",
    "att_roll",
    "yis_roll",
    "att_pitch",
    "yis_pitch",
    "gyro_bias_ready",
    "gyro_bias_x_dps",
    "gyro_bias_y_dps",
    "gyro_bias_z_dps",
    "raw_gyro_x_dps",
    "raw_gyro_y_dps",
    "raw_gyro_z_dps",
    "raw_gyro_norm_dps",
    "used_gyro_x_dps",
    "used_gyro_y_dps",
    "used_gyro_z_dps",
    "acc_trust",
    "static_time_s",
    "acc_error_x",
    "acc_error_y",
    "acc_error_z",
    "corr_x",
    "corr_y",
    "corr_z",
    "corr_dot_g",
    "final_gyro_x_dps",
    "final_gyro_y_dps",
    "final_gyro_z_dps",
    "raw_acc_x",
    "raw_acc_y",
    "raw_acc_z",
    "imu_temp_c",
    "update_rate_hz",
    "yis_euler_valid",
]

EXPECTED_FIELDS = CORE_REPLAY_FIELDS


@dataclass(frozen=True)
class Sample:
    index: int
    values: dict[str, float]


@dataclass(frozen=True)
class RunSummary:
    kind: str
    start_index: int
    end_index: int
    duration_s: float
    yaw_start_deg: float
    yaw_end_deg: float
    yaw_delta_deg: float
    yaw_abs_max_deg: float
    roll_abs_p95_deg: float
    pitch_abs_p95_deg: float
    acc_trust_mean: float
    gyro_p95_dps: float
    bias_z_start_dps: float
    bias_z_end_dps: float


@dataclass(frozen=True)
class Analysis:
    effective_start_index: int
    sample_rate_hz: float
    duration_s: float
    effective_yaw_start_deg: float
    effective_yaw_end_deg: float
    effective_yaw_delta_deg: float
    yaw_abs_p50_deg: float
    yaw_abs_p95_deg: float
    yaw_abs_max_deg: float
    quat_angle_p50_deg: float
    quat_angle_p95_deg: float
    quat_angle_max_deg: float
    roll_abs_p95_deg: float
    pitch_abs_p95_deg: float
    counts: dict[str, int]
    runs: list[RunSummary]
    top_yaw_error_indices: list[int]
    largest_yaw_step_indices: list[int]


def wrap180(value: float) -> float:
    return ((value + 180.0) % 360.0) - 180.0


def percentile(values: Sequence[float], percent: float) -> float:
    finite = sorted(value for value in values if math.isfinite(value))
    if not finite:
        return float("nan")
    index = (len(finite) - 1) * percent / 100.0
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
        return finite[int(index)]
    return finite[lower] + (finite[upper] - finite[lower]) * (index - lower)


def mean(values: Sequence[float]) -> float:
    finite = [value for value in values if math.isfinite(value)]
    return statistics.fmean(finite) if finite else float("nan")


def parse_vofa_csv(path: str | Path) -> list[Sample]:
    csv_path = Path(path)
    records: list[Sample] = []

    with csv_path.open("r", newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            return []

        for row_index, row in enumerate(reader):
            values = _extract_values(row)
            if values is not None:
                records.append(Sample(index=row_index, values=values))

    return records


def analyze_records(records: Sequence[Sample], row_rate_hz: float = 50.0) -> Analysis:
    if not records:
        raise ValueError("no valid VOFA records")

    sample_rate_hz = _sample_rate(records, row_rate_hz)
    effective_start = _effective_start_index(records)
    quat_alignment = _quat_alignment(records[effective_start])
    effective_records = list(records[effective_start:])
    yaw_errors = [_yaw_error(sample) for sample in effective_records]
    roll_errors = [_roll_error(sample) for sample in effective_records]
    pitch_errors = [_pitch_error(sample) for sample in effective_records]
    quat_angles = [_quat_angle_error(sample, quat_alignment) for sample in effective_records]
    yaw_abs = [abs(value) for value in yaw_errors]

    counts = {
        "abs_yaw_error_gt_3deg": sum(value > 3.0 for value in yaw_abs),
        "abs_yaw_error_gt_5deg": sum(value > 5.0 for value in yaw_abs),
        "abs_yaw_error_gt_10deg": sum(value > 10.0 for value in yaw_abs),
        "abs_roll_error_gt_5deg": sum(abs(value) > 5.0 for value in roll_errors),
        "abs_pitch_error_gt_5deg": sum(abs(value) > 5.0 for value in pitch_errors),
        "acc_trust_lt_0_2": sum(_field(sample, "acc_trust") < 0.2 for sample in effective_records),
        "gyro_norm_gt_800dps": sum(_field(sample, "raw_gyro_norm_dps") > 800.0 for sample in effective_records),
    }

    runs = _segment_runs(records, effective_start, sample_rate_hz)
    top_yaw_error_indices = sorted(
        range(effective_start, len(records)),
        key=lambda idx: abs(_yaw_error(records[idx])),
        reverse=True,
    )[:8]
    largest_yaw_step_indices = sorted(
        range(effective_start + 1, len(records)),
        key=lambda idx: abs(wrap180(_yaw_error(records[idx]) - _yaw_error(records[idx - 1]))),
        reverse=True,
    )[:8]

    return Analysis(
        effective_start_index=effective_start,
        sample_rate_hz=sample_rate_hz,
        duration_s=len(records) / sample_rate_hz,
        effective_yaw_start_deg=yaw_errors[0],
        effective_yaw_end_deg=yaw_errors[-1],
        effective_yaw_delta_deg=wrap180(yaw_errors[-1] - yaw_errors[0]),
        yaw_abs_p50_deg=percentile(yaw_abs, 50.0),
        yaw_abs_p95_deg=percentile(yaw_abs, 95.0),
        yaw_abs_max_deg=max(yaw_abs),
        quat_angle_p50_deg=percentile(quat_angles, 50.0),
        quat_angle_p95_deg=percentile(quat_angles, 95.0),
        quat_angle_max_deg=max(quat_angles),
        roll_abs_p95_deg=percentile([abs(value) for value in roll_errors], 95.0),
        pitch_abs_p95_deg=percentile([abs(value) for value in pitch_errors], 95.0),
        counts=counts,
        runs=runs,
        top_yaw_error_indices=top_yaw_error_indices,
        largest_yaw_step_indices=largest_yaw_step_indices,
    )


def format_report(records: Sequence[Sample], analysis: Analysis) -> str:
    lines = [
        f"rows={len(records)} rate_hz={analysis.sample_rate_hz:.3f} duration_s={analysis.duration_s:.3f}",
        f"effective_start_index={analysis.effective_start_index} effective_start_t={analysis.effective_start_index / analysis.sample_rate_hz:.3f}s",
        (
            "effective_yaw_error="
            f"{analysis.effective_yaw_start_deg:.3f}->{analysis.effective_yaw_end_deg:.3f}deg "
            f"delta={analysis.effective_yaw_delta_deg:.3f}deg"
        ),
        (
            "quat_angle="
            f"p50={analysis.quat_angle_p50_deg:.3f}deg "
            f"p95={analysis.quat_angle_p95_deg:.3f}deg "
            f"max={analysis.quat_angle_max_deg:.3f}deg"
        ),
        (
            "yaw_abs="
            f"p50={analysis.yaw_abs_p50_deg:.3f}deg "
            f"p95={analysis.yaw_abs_p95_deg:.3f}deg "
            f"max={analysis.yaw_abs_max_deg:.3f}deg"
        ),
        f"roll_abs_p95={analysis.roll_abs_p95_deg:.3f}deg pitch_abs_p95={analysis.pitch_abs_p95_deg:.3f}deg",
        "counts: "
        + ", ".join(f"{name}={value}" for name, value in analysis.counts.items()),
        "runs:",
    ]

    for run in _interesting_runs(analysis.runs):
        lines.append(
            f"  {run.kind:7s} t={run.start_index / analysis.sample_rate_hz:.2f}-{run.end_index / analysis.sample_rate_hz:.2f}s "
            f"len={run.duration_s:.2f}s yaw={run.yaw_start_deg:.2f}->{run.yaw_end_deg:.2f} "
            f"d={run.yaw_delta_deg:.2f} max_abs={run.yaw_abs_max_deg:.2f} "
            f"roll_p95={run.roll_abs_p95_deg:.2f} pitch_p95={run.pitch_abs_p95_deg:.2f} "
            f"trust_mean={run.acc_trust_mean:.2f} gyro_p95={run.gyro_p95_dps:.1f} "
            f"bias_z={run.bias_z_start_dps:.2f}->{run.bias_z_end_dps:.2f}"
        )

    lines.append("top_abs_yaw_error:")
    for idx in analysis.top_yaw_error_indices:
        sample = records[idx]
        lines.append(
            f"  t={idx / analysis.sample_rate_hz:.3f}s yaw_err={_yaw_error(sample):.3f} "
            f"roll_err={_roll_error(sample):.3f} pitch_err={_pitch_error(sample):.3f} "
            f"gyro={_field(sample, 'raw_gyro_norm_dps'):.1f} trust={_field(sample, 'acc_trust'):.2f} "
            f"bias_z={_field(sample, 'gyro_bias_z_dps'):.2f}"
        )

    lines.append("largest_yaw_error_steps:")
    for idx in analysis.largest_yaw_step_indices:
        prev = records[idx - 1]
        sample = records[idx]
        lines.append(
            f"  t={idx / analysis.sample_rate_hz:.3f}s dyaw_err={wrap180(_yaw_error(sample) - _yaw_error(prev)):+.3f} "
            f"yaw={_yaw_error(prev):.3f}->{_yaw_error(sample):.3f} "
            f"d_att={wrap180(_field(sample, 'att_yaw') - _field(prev, 'att_yaw')):+.3f} "
            f"d_yis={wrap180(_field(sample, 'yis_yaw') - _field(prev, 'yis_yaw')):+.3f} "
            f"gyro=({_field(sample, 'raw_gyro_x_dps'):.1f},{_field(sample, 'raw_gyro_y_dps'):.1f},{_field(sample, 'raw_gyro_z_dps'):.1f}) "
            f"trust={_field(sample, 'acc_trust'):.2f}"
        )

    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Analyze YIS106 VOFA attitude CSV process error.")
    parser.add_argument("csv_path", type=Path)
    parser.add_argument(
        "--row-rate",
        type=float,
        default=50.0,
        help="fallback CSV row rate in Hz when t_s is unavailable or too coarse",
    )
    args = parser.parse_args(argv)

    records = parse_vofa_csv(args.csv_path)
    analysis = analyze_records(records, row_rate_hz=args.row_rate)
    print(format_report(records, analysis))
    return 0


def _extract_values(row: dict[str, str]) -> dict[str, float] | None:
    values: dict[str, float] = {}
    try:
        if all(f"I{idx}" in row for idx in range(len(DEBUG_FIELDS))):
            for idx, field in enumerate(DEBUG_FIELDS):
                values[field] = float(row[f"I{idx}"])
            return _normalize_debug_values(values)
        if all(field in row for field in DEBUG_FIELDS):
            for field in DEBUG_FIELDS:
                values[field] = float(row[field])
            return _normalize_debug_values(values)
        if all(f"I{idx}" in row for idx in range(len(CORE_REPLAY_FIELDS))):
            for idx, field in enumerate(CORE_REPLAY_FIELDS):
                values[field] = float(row[f"I{idx}"])
            return _normalize_core_values(values)
        if all(field in row for field in CORE_REPLAY_FIELDS):
            for field in CORE_REPLAY_FIELDS:
                values[field] = float(row[field])
            return _normalize_core_values(values)
        if all(f"I{idx}" in row for idx in range(len(EULER_REPLAY_FIELDS))):
            for idx, field in enumerate(EULER_REPLAY_FIELDS):
                values[field] = float(row[f"I{idx}"])
            return _normalize_euler_values(values)
        if all(field in row for field in EULER_REPLAY_FIELDS):
            for field in EULER_REPLAY_FIELDS:
                values[field] = float(row[field])
            return _normalize_euler_values(values)
        else:
            return None
    except (TypeError, ValueError):
        return None

    return None


def _normalize_core_values(core: dict[str, float]) -> dict[str, float]:
    yis_q = _normalize_quat((core["yis_q0"], core["yis_q1"], core["yis_q2"], core["yis_q3"]))
    att_q = _normalize_quat((core["att_q0"], core["att_q1"], core["att_q2"], core["att_q3"]))
    yis_roll, yis_pitch, yis_yaw = _euler_from_quat(yis_q)
    att_roll, att_pitch, att_yaw = _euler_from_quat(att_q)
    gyro_norm = math.sqrt(
        core["gyro_x_dps"] * core["gyro_x_dps"]
        + core["gyro_y_dps"] * core["gyro_y_dps"]
        + core["gyro_z_dps"] * core["gyro_z_dps"]
    )
    return {
        "t_s": core["t_s"],
        "att_yaw": att_yaw,
        "yis_yaw": yis_yaw,
        "yaw_error": wrap180(att_yaw - yis_yaw),
        "att_roll": att_roll,
        "yis_roll": yis_roll,
        "att_pitch": att_pitch,
        "yis_pitch": yis_pitch,
        "att_q0": att_q[0],
        "att_q1": att_q[1],
        "att_q2": att_q[2],
        "att_q3": att_q[3],
        "yis_q0": yis_q[0],
        "yis_q1": yis_q[1],
        "yis_q2": yis_q[2],
        "yis_q3": yis_q[3],
        "gyro_bias_ready": 1.0,
        "gyro_bias_x_dps": 0.0,
        "gyro_bias_y_dps": 0.0,
        "gyro_bias_z_dps": 0.0,
        "raw_gyro_x_dps": core["gyro_x_dps"],
        "raw_gyro_y_dps": core["gyro_y_dps"],
        "raw_gyro_z_dps": core["gyro_z_dps"],
        "raw_gyro_norm_dps": gyro_norm,
        "used_gyro_x_dps": core["gyro_x_dps"],
        "used_gyro_y_dps": core["gyro_y_dps"],
        "used_gyro_z_dps": core["gyro_z_dps"],
        "acc_trust": 1.0,
        "static_time_s": 0.0,
        "acc_error_x": 0.0,
        "acc_error_y": 0.0,
        "acc_error_z": 0.0,
        "corr_x": 0.0,
        "corr_y": 0.0,
        "corr_z": 0.0,
        "corr_dot_g": 0.0,
        "final_gyro_x_dps": core["gyro_x_dps"],
        "final_gyro_y_dps": core["gyro_y_dps"],
        "final_gyro_z_dps": core["gyro_z_dps"],
        "raw_acc_x": core["acc_x"],
        "raw_acc_y": core["acc_y"],
        "raw_acc_z": core["acc_z"],
        "imu_temp_c": 0.0,
        "update_rate_hz": 0.0,
        "yis_euler_valid": 1.0,
    }


def _normalize_euler_values(core: dict[str, float]) -> dict[str, float]:
    yis_q = _quat_from_euler(core["yis_roll"], core["yis_pitch"], core["yis_yaw"])
    att_q = _quat_from_euler(core["att_roll"], core["att_pitch"], core["att_yaw"])
    values = dict(core)
    values.update(
        {
            "yis_q0": yis_q[0],
            "yis_q1": yis_q[1],
            "yis_q2": yis_q[2],
            "yis_q3": yis_q[3],
            "att_q0": att_q[0],
            "att_q1": att_q[1],
            "att_q2": att_q[2],
            "att_q3": att_q[3],
        }
    )
    return _normalize_core_values(values)


def _normalize_debug_values(debug: dict[str, float]) -> dict[str, float]:
    debug = dict(debug)
    debug.setdefault("t_s", 0.0)
    yis_q = _quat_from_euler(debug["yis_roll"], debug["yis_pitch"], debug["yis_yaw"])
    att_q = _quat_from_euler(debug["att_roll"], debug["att_pitch"], debug["att_yaw"])
    debug.setdefault("yis_q0", yis_q[0])
    debug.setdefault("yis_q1", yis_q[1])
    debug.setdefault("yis_q2", yis_q[2])
    debug.setdefault("yis_q3", yis_q[3])
    debug.setdefault("att_q0", att_q[0])
    debug.setdefault("att_q1", att_q[1])
    debug.setdefault("att_q2", att_q[2])
    debug.setdefault("att_q3", att_q[3])
    return debug


def _effective_start_index(records: Sequence[Sample]) -> int:
    for idx in range(1, len(records)):
        if _field(records[idx - 1], "gyro_bias_ready") <= 0.5 < _field(records[idx], "gyro_bias_ready"):
            return idx

    for idx, sample in enumerate(records):
        if _field(sample, "gyro_bias_ready") > 0.5:
            return idx

    return 0


def _sample_rate(records: Sequence[Sample], fallback_rate_hz: float) -> float:
    times = [_field(sample, "t_s") for sample in records if "t_s" in sample.values]
    if len(times) >= 2:
        deltas = [
            times[index] - times[index - 1]
            for index in range(1, len(times))
            if times[index] > times[index - 1]
        ]
        if deltas:
            return 1.0 / percentile(deltas, 50.0)

    return fallback_rate_hz


def _segment_runs(records: Sequence[Sample], start_index: int, sample_rate_hz: float) -> list[RunSummary]:
    runs: list[RunSummary] = []
    run_start = start_index
    run_kind = _sample_kind(records[start_index])

    for idx in range(start_index + 1, len(records)):
        kind = _sample_kind(records[idx])
        if kind != run_kind:
            runs.append(_summarize_run(records, run_start, idx - 1, run_kind, sample_rate_hz))
            run_start = idx
            run_kind = kind

    runs.append(_summarize_run(records, run_start, len(records) - 1, run_kind, sample_rate_hz))
    return runs


def _summarize_run(
    records: Sequence[Sample],
    start_index: int,
    end_index: int,
    kind: str,
    sample_rate_hz: float,
) -> RunSummary:
    window = records[start_index : end_index + 1]
    yaw_errors = [_yaw_error(sample) for sample in window]
    roll_errors = [_roll_error(sample) for sample in window]
    pitch_errors = [_pitch_error(sample) for sample in window]
    return RunSummary(
        kind=kind,
        start_index=start_index,
        end_index=end_index,
        duration_s=len(window) / sample_rate_hz,
        yaw_start_deg=yaw_errors[0],
        yaw_end_deg=yaw_errors[-1],
        yaw_delta_deg=wrap180(yaw_errors[-1] - yaw_errors[0]),
        yaw_abs_max_deg=max(abs(value) for value in yaw_errors),
        roll_abs_p95_deg=percentile([abs(value) for value in roll_errors], 95.0),
        pitch_abs_p95_deg=percentile([abs(value) for value in pitch_errors], 95.0),
        acc_trust_mean=mean([_field(sample, "acc_trust") for sample in window]),
        gyro_p95_dps=percentile([_field(sample, "raw_gyro_norm_dps") for sample in window], 95.0),
        bias_z_start_dps=_field(window[0], "gyro_bias_z_dps"),
        bias_z_end_dps=_field(window[-1], "gyro_bias_z_dps"),
    )


def _interesting_runs(runs: Iterable[RunSummary]) -> list[RunSummary]:
    selected = [
        run
        for run in runs
        if run.duration_s >= 0.20 or abs(run.yaw_delta_deg) >= 1.0 or run.yaw_abs_max_deg >= 8.0
    ]
    return selected[:30]


def _sample_kind(sample: Sample) -> str:
    if (
        _field(sample, "raw_gyro_norm_dps") < 2.0
        and _field(sample, "acc_trust") > 0.8
        and _acc_norm_error(sample) < 0.2
    ):
        return "static"
    if _field(sample, "raw_gyro_norm_dps") >= 20.0 or _field(sample, "acc_trust") < 0.2:
        return "dynamic"
    return "middle"


def _field(sample: Sample, name: str) -> float:
    return sample.values[name]


def _yaw_error(sample: Sample) -> float:
    return wrap180(_field(sample, "att_yaw") - _field(sample, "yis_yaw"))


def _roll_error(sample: Sample) -> float:
    return wrap180(_field(sample, "att_roll") - _field(sample, "yis_roll"))


def _pitch_error(sample: Sample) -> float:
    return _field(sample, "att_pitch") - _field(sample, "yis_pitch")


def _quat_angle_error(sample: Sample, alignment: tuple[float, float, float, float]) -> float:
    att_q = (
        _field(sample, "att_q0"),
        _field(sample, "att_q1"),
        _field(sample, "att_q2"),
        _field(sample, "att_q3"),
    )
    yis_q = (
        _field(sample, "yis_q0"),
        _field(sample, "yis_q1"),
        _field(sample, "yis_q2"),
        _field(sample, "yis_q3"),
    )
    aligned_att_q = _quat_multiply(alignment, _normalize_quat(att_q))
    dot = abs(sum(a * b for a, b in zip(_normalize_quat(aligned_att_q), _normalize_quat(yis_q))))
    dot = clamp(dot, -1.0, 1.0)
    return 2.0 * math.acos(dot) * 180.0 / math.pi


def _quat_alignment(sample: Sample) -> tuple[float, float, float, float]:
    att_q = (
        _field(sample, "att_q0"),
        _field(sample, "att_q1"),
        _field(sample, "att_q2"),
        _field(sample, "att_q3"),
    )
    yis_q = (
        _field(sample, "yis_q0"),
        _field(sample, "yis_q1"),
        _field(sample, "yis_q2"),
        _field(sample, "yis_q3"),
    )
    return _quat_multiply(_normalize_quat(yis_q), _quat_inverse(_normalize_quat(att_q)))


def _acc_norm_error(sample: Sample) -> float:
    norm = math.sqrt(
        _field(sample, "raw_acc_x") ** 2
        + _field(sample, "raw_acc_y") ** 2
        + _field(sample, "raw_acc_z") ** 2
    )
    return abs(norm - 9.80665)


def _normalize_quat(quat: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    norm = math.sqrt(sum(value * value for value in quat))
    if norm <= 1.0e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return tuple(value / norm for value in quat)


def _quat_inverse(quat: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    q0, q1, q2, q3 = _normalize_quat(quat)
    return (q0, -q1, -q2, -q3)


def _quat_multiply(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    a0, a1, a2, a3 = left
    b0, b1, b2, b3 = right
    return _normalize_quat(
        (
            a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3,
            a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
            a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1,
            a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0,
        )
    )


def _quat_from_euler(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    roll = roll_deg * math.pi / 180.0
    pitch = pitch_deg * math.pi / 180.0
    yaw = yaw_deg * math.pi / 180.0
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return _normalize_quat(
        (
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )
    )


def _euler_from_quat(quat: tuple[float, float, float, float]) -> tuple[float, float, float]:
    q0, q1, q2, q3 = _normalize_quat(quat)
    sin_pitch = clamp(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0)
    roll = math.atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
    return (wrap180(roll * 180.0 / math.pi), wrap180(pitch * 180.0 / math.pi), wrap180(yaw * 180.0 / math.pi))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


if __name__ == "__main__":
    raise SystemExit(main())
