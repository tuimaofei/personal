import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


EXPECTED_FIELDS = [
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
    "yis_yaw_deg",
    "att_yaw_deg",
]


@dataclass(frozen=True)
class CaptureRecord:
    pc_time_s: float
    sample_index: int
    values: list[float]


def field_names_for_count(count: int) -> list[str]:
    if count == len(EXPECTED_FIELDS):
        return list(EXPECTED_FIELDS)
    return [f"field_{index:02d}" for index in range(count)]


def write_csv(path: Path, records: Iterable[CaptureRecord]) -> None:
    record_list = list(records)
    max_count = max((len(record.values) for record in record_list), default=len(EXPECTED_FIELDS))
    value_fields = field_names_for_count(max_count)
    headers = ["pc_time_s", "sample_index", "frame_float_count", *value_fields]

    with Path(path).open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=headers)
        writer.writeheader()
        for record in record_list:
            row = {
                "pc_time_s": f"{record.pc_time_s:.6f}",
                "sample_index": str(record.sample_index),
                "frame_float_count": str(len(record.values)),
            }
            names = field_names_for_count(len(record.values))
            for name, value in zip(names, record.values):
                row[name] = f"{value:.6f}"
            writer.writerow(row)
