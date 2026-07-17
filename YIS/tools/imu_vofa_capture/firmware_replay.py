import csv
import subprocess
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory


VOFA_FIELD_COUNT = 15


@dataclass(frozen=True)
class FirmwareReplaySample:
    index: int
    t_s: float
    q0: float
    q1: float
    q2: float
    q3: float
    roll: float
    pitch: float
    yaw: float
    acc_trust: float
    bias_x_dps: float
    bias_y_dps: float
    bias_z_dps: float
    static_time_s: float
    update_rate_hz: float


def replay_csv(csv_path: Path, build_dir: Path | None = None) -> list[FirmwareReplaySample]:
    csv_path = Path(csv_path)
    if build_dir is None:
        with TemporaryDirectory() as temp_dir:
            return replay_csv(csv_path, Path(temp_dir))

    build_dir = Path(build_dir)
    build_dir.mkdir(parents=True, exist_ok=True)
    prepared_csv = build_dir / "firmware_replay_input.csv"
    _write_longest_monotonic_segment(csv_path, prepared_csv)
    runner = _compile_runner(build_dir)
    completed = subprocess.run(
        [str(runner), str(prepared_csv)],
        check=True,
        capture_output=True,
        text=True,
    )
    return _parse_runner_stdout(completed.stdout)


def _compile_runner(build_dir: Path) -> Path:
    root = Path(__file__).resolve().parents[2]
    firmware_dir = root / "YIS106+stm32f405_imu" / "MDK-ARM"
    runner_source = Path(__file__).with_name("firmware_replay_runner.c")
    attitude_source = firmware_dir / "imu_attitude.c"
    exe = build_dir / "firmware_replay_runner.exe"
    command = [
        "gcc",
        "-std=c99",
        "-O2",
        "-Wall",
        "-Wextra",
        f"-I{firmware_dir}",
        str(runner_source),
        str(attitude_source),
        "-lm",
        "-o",
        str(exe),
    ]
    subprocess.run(command, check=True, capture_output=True, text=True)
    return exe


def _write_longest_monotonic_segment(src: Path, dst: Path) -> None:
    with src.open(newline="") as input_file:
        rows = list(csv.reader(input_file))
    if not rows:
        raise ValueError("empty csv")

    header = rows[0]
    data_rows = [row for row in rows[1:] if row]
    if len(header) < VOFA_FIELD_COUNT:
        raise ValueError(f"expected at least {VOFA_FIELD_COUNT} fields, got {len(header)}")

    segments: list[list[list[str]]] = []
    current: list[list[str]] = []
    previous_t: float | None = None
    for row in data_rows:
        if len(row) < VOFA_FIELD_COUNT:
            continue
        t_s = float(row[0])
        if previous_t is not None and t_s < previous_t:
            if current:
                segments.append(current)
            current = []
        current.append(row[:VOFA_FIELD_COUNT])
        previous_t = t_s
    if current:
        segments.append(current)
    if not segments:
        raise ValueError("csv has no valid VOFA data rows")

    segment = max(segments, key=len)
    t0 = float(segment[0][0])
    with dst.open("w", newline="") as output_file:
        writer = csv.writer(output_file, lineterminator="\n")
        writer.writerow(header[:VOFA_FIELD_COUNT])
        for row in segment:
            normalized = list(row)
            normalized[0] = f"{float(row[0]) - t0:.9f}"
            writer.writerow(normalized)


def _parse_runner_stdout(stdout: str) -> list[FirmwareReplaySample]:
    rows = csv.DictReader(stdout.splitlines())
    samples: list[FirmwareReplaySample] = []
    for row in rows:
        samples.append(
            FirmwareReplaySample(
                index=int(row["index"]),
                t_s=float(row["t_s"]),
                q0=float(row["q0"]),
                q1=float(row["q1"]),
                q2=float(row["q2"]),
                q3=float(row["q3"]),
                roll=float(row["roll"]),
                pitch=float(row["pitch"]),
                yaw=float(row["yaw"]),
                acc_trust=float(row["acc_trust"]),
                bias_x_dps=float(row["bias_x_dps"]),
                bias_y_dps=float(row["bias_y_dps"]),
                bias_z_dps=float(row["bias_z_dps"]),
                static_time_s=float(row["static_time_s"]),
                update_rate_hz=float(row["update_rate_hz"]),
            )
        )
    return samples
