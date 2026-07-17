import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from tools.imu_vofa_capture.process_analysis import (
    Sample,
    analyze_records,
    parse_vofa_csv,
    percentile,
    wrap180,
)


DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi


@dataclass(frozen=True)
class ReplayResult:
    name: str
    yaw_error_start_deg: float
    yaw_error_end_deg: float
    yaw_error_delta_deg: float
    yaw_abs_p50_deg: float
    yaw_abs_p95_deg: float
    yaw_abs_max_deg: float
    roll_abs_p95_deg: float
    pitch_abs_p95_deg: float


def quat_from_euler(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    roll = roll_deg * DEG_TO_RAD
    pitch = pitch_deg * DEG_TO_RAD
    yaw = yaw_deg * DEG_TO_RAD
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return normalize_quat(
        (
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )
    )


def euler_from_quat(quat: tuple[float, float, float, float]) -> tuple[float, float, float]:
    q0, q1, q2, q3 = quat
    sin_pitch = max(-1.0, min(1.0, 2.0 * (q0 * q2 - q3 * q1)))
    roll = math.atan2(
        2.0 * (q0 * q1 + q2 * q3),
        1.0 - 2.0 * (q1 * q1 + q2 * q2),
    )
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(
        2.0 * (q0 * q3 + q1 * q2),
        1.0 - 2.0 * (q2 * q2 + q3 * q3),
    )
    return (wrap180(roll * RAD_TO_DEG), wrap180(pitch * RAD_TO_DEG), wrap180(yaw * RAD_TO_DEG))


def normalize_quat(quat: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    q0, q1, q2, q3 = quat
    norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if norm <= 1.0e-12:
        return (1.0, 0.0, 0.0, 0.0)
    inv_norm = 1.0 / norm
    return (q0 * inv_norm, q1 * inv_norm, q2 * inv_norm, q3 * inv_norm)


def step_quat_linear(
    quat: tuple[float, float, float, float],
    gyro_dps: tuple[float, float, float],
    dt_s: float,
) -> tuple[float, float, float, float]:
    q0, q1, q2, q3 = quat
    wx, wy, wz = (value * DEG_TO_RAD for value in gyro_dps)
    return normalize_quat(
        (
            q0 + 0.5 * (-q1 * wx - q2 * wy - q3 * wz) * dt_s,
            q1 + 0.5 * (q0 * wx + q2 * wz - q3 * wy) * dt_s,
            q2 + 0.5 * (q0 * wy - q1 * wz + q3 * wx) * dt_s,
            q3 + 0.5 * (q0 * wz + q1 * wy - q2 * wx) * dt_s,
        )
    )


def step_quat_delta(
    quat: tuple[float, float, float, float],
    gyro_dps: tuple[float, float, float],
    dt_s: float,
) -> tuple[float, float, float, float]:
    dtheta = tuple(value * DEG_TO_RAD * dt_s for value in gyro_dps)
    return apply_delta_quat(quat, dtheta)


def step_quat_delta_coning(
    quat: tuple[float, float, float, float],
    gyro_dps: tuple[float, float, float],
    prev_gyro_dps: tuple[float, float, float] | None,
    dt_s: float,
) -> tuple[float, float, float, float]:
    if prev_gyro_dps is None:
        return step_quat_delta(quat, gyro_dps, dt_s)

    wx0, wy0, wz0 = (value * DEG_TO_RAD for value in prev_gyro_dps)
    wx1, wy1, wz1 = (value * DEG_TO_RAD for value in gyro_dps)
    cross_x = wy0 * wz1 - wz0 * wy1
    cross_y = wz0 * wx1 - wx0 * wz1
    cross_z = wx0 * wy1 - wy0 * wx1
    dtheta = (
        0.5 * (wx0 + wx1) * dt_s + (1.0 / 12.0) * cross_x * dt_s * dt_s,
        0.5 * (wy0 + wy1) * dt_s + (1.0 / 12.0) * cross_y * dt_s * dt_s,
        0.5 * (wz0 + wz1) * dt_s + (1.0 / 12.0) * cross_z * dt_s * dt_s,
    )
    return apply_delta_quat(quat, dtheta)


def apply_delta_quat(
    quat: tuple[float, float, float, float],
    dtheta: tuple[float, float, float],
) -> tuple[float, float, float, float]:
    dx, dy, dz = dtheta
    angle = math.sqrt(dx * dx + dy * dy + dz * dz)
    if angle < 1.0e-12:
        delta = (1.0, 0.5 * dx, 0.5 * dy, 0.5 * dz)
    else:
        half_angle = 0.5 * angle
        scale = math.sin(half_angle) / angle
        delta = (math.cos(half_angle), dx * scale, dy * scale, dz * scale)
    return quat_multiply(quat, delta)


def quat_multiply(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    a0, a1, a2, a3 = left
    b0, b1, b2, b3 = right
    return normalize_quat(
        (
            a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3,
            a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
            a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1,
            a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0,
        )
    )


def replay_records(
    records: Sequence[Sample],
    start_index: int | None = None,
    gyro_source: str = "final",
    row_rate_hz: float = 50.0,
) -> list[ReplayResult]:
    if not records:
        raise ValueError("no valid VOFA records")
    if start_index is None:
        start_index = analyze_records(records).effective_start_index

    return [
        _run_variant(records, start_index, gyro_source, "linear", row_rate_hz),
        _run_variant(records, start_index, gyro_source, "delta", row_rate_hz),
        _run_variant(records, start_index, gyro_source, "delta_coning", row_rate_hz),
    ]


def format_replay_report(results: Sequence[ReplayResult], start_index: int, sample_rate_hz: float) -> str:
    lines = [f"replay_start_index={start_index} replay_start_t={start_index / sample_rate_hz:.3f}s"]
    for result in results:
        lines.append(
            f"{result.name:13s} yaw={result.yaw_error_start_deg:.3f}->{result.yaw_error_end_deg:.3f}deg "
            f"delta={result.yaw_error_delta_deg:.3f}deg "
            f"yaw_abs_p50={result.yaw_abs_p50_deg:.3f}deg "
            f"yaw_abs_p95={result.yaw_abs_p95_deg:.3f}deg "
            f"yaw_abs_max={result.yaw_abs_max_deg:.3f}deg "
            f"roll_abs_p95={result.roll_abs_p95_deg:.3f}deg "
            f"pitch_abs_p95={result.pitch_abs_p95_deg:.3f}deg"
        )
    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay VOFA raw gyro through candidate quaternion integrators.")
    parser.add_argument("csv_path", type=Path)
    parser.add_argument(
        "--gyro-source",
        choices=["final", "used", "raw"],
        default="final",
        help="gyro channels used as replay input",
    )
    parser.add_argument(
        "--row-rate",
        type=float,
        default=50.0,
        help="CSV row rate in Hz; firmware VOFA output is currently 50Hz by default",
    )
    args = parser.parse_args(argv)

    records = parse_vofa_csv(args.csv_path)
    process = analyze_records(records, row_rate_hz=args.row_rate)
    results = replay_records(records, process.effective_start_index, args.gyro_source, row_rate_hz=args.row_rate)
    print(f"gyro_source={args.gyro_source}")
    print(format_replay_report(results, process.effective_start_index, process.sample_rate_hz))
    return 0


def _run_variant(
    records: Sequence[Sample],
    start_index: int,
    gyro_source: str,
    name: str,
    row_rate_hz: float,
) -> ReplayResult:
    start = records[start_index]
    quat = quat_from_euler(_field(start, "yis_roll"), _field(start, "yis_pitch"), _field(start, "yis_yaw"))
    prev_gyro: tuple[float, float, float] | None = None
    yaw_errors: list[float] = []
    roll_errors: list[float] = []
    pitch_errors: list[float] = []

    for idx in range(start_index, len(records)):
        sample = records[idx]
        if idx > start_index:
            gyro = _gyro(sample, gyro_source)
            dt_s = 1.0 / row_rate_hz
            if name == "linear":
                quat = step_quat_linear(quat, gyro, dt_s)
            elif name == "delta":
                quat = step_quat_delta(quat, gyro, dt_s)
            elif name == "delta_coning":
                quat = step_quat_delta_coning(quat, gyro, prev_gyro, dt_s)
            else:
                raise ValueError(f"unknown replay variant: {name}")
            prev_gyro = gyro

        roll, pitch, yaw = euler_from_quat(quat)
        roll_errors.append(wrap180(roll - _field(sample, "yis_roll")))
        pitch_errors.append(wrap180(pitch - _field(sample, "yis_pitch")))
        yaw_errors.append(wrap180(yaw - _field(sample, "yis_yaw")))

    yaw_abs = [abs(value) for value in yaw_errors]
    return ReplayResult(
        name=name,
        yaw_error_start_deg=yaw_errors[0],
        yaw_error_end_deg=yaw_errors[-1],
        yaw_error_delta_deg=wrap180(yaw_errors[-1] - yaw_errors[0]),
        yaw_abs_p50_deg=percentile(yaw_abs, 50.0),
        yaw_abs_p95_deg=percentile(yaw_abs, 95.0),
        yaw_abs_max_deg=max(yaw_abs),
        roll_abs_p95_deg=percentile([abs(value) for value in roll_errors], 95.0),
        pitch_abs_p95_deg=percentile([abs(value) for value in pitch_errors], 95.0),
    )


def _gyro(sample: Sample, source: str) -> tuple[float, float, float]:
    if source == "final":
        return (
            _field(sample, "final_gyro_x_dps"),
            _field(sample, "final_gyro_y_dps"),
            _field(sample, "final_gyro_z_dps"),
        )
    if source == "used":
        return (
            _field(sample, "used_gyro_x_dps"),
            _field(sample, "used_gyro_y_dps"),
            _field(sample, "used_gyro_z_dps"),
        )
    if source == "raw":
        return (
            _field(sample, "raw_gyro_x_dps"),
            _field(sample, "raw_gyro_y_dps"),
            _field(sample, "raw_gyro_z_dps"),
        )
    raise ValueError(f"unknown gyro source: {source}")


def _dt(sample: Sample) -> float:
    rate = _field(sample, "update_rate_hz")
    if rate > 0.0 and math.isfinite(rate):
        return 1.0 / rate
    return 0.005


def _field(sample: Sample, name: str) -> float:
    return sample.values[name]


if __name__ == "__main__":
    raise SystemExit(main())
