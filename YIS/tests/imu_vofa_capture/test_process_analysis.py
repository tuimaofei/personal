import tempfile
import unittest
from pathlib import Path

from tools.imu_vofa_capture.process_analysis import (
    analyze_records,
    parse_vofa_csv,
    wrap180,
)


def row(
    att_yaw,
    yis_yaw,
    att_roll=0.0,
    yis_roll=0.0,
    att_pitch=0.0,
    yis_pitch=0.0,
    bias_ready=1.0,
    bias_z=-0.1,
    gyro_norm=0.1,
    acc_trust=1.0,
    static_time=0.0,
):
    values = [0.0] * 36
    values[0] = att_yaw
    values[1] = yis_yaw
    values[2] = wrap180(att_yaw - yis_yaw)
    values[3] = att_roll
    values[4] = yis_roll
    values[5] = att_pitch
    values[6] = yis_pitch
    values[7] = bias_ready
    values[10] = bias_z
    values[14] = gyro_norm
    values[18] = acc_trust
    values[19] = static_time
    values[30] = 0.0
    values[31] = 0.0
    values[32] = 9.80665
    values[34] = 200.0
    values[35] = 1.0
    return values


class ProcessAnalysisTest(unittest.TestCase):
    def test_parses_quaternion_replay_csv_and_reports_quat_error(self):
        rows = [
            [0.000, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.005, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0, 0.9999619, 0.0, 0.0, 0.0087265, 0.9998477, 0.0, 0.0, 0.0174524],
            [0.010, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0, 0.9998477, 0.0, 0.0, 0.0174524, 0.9996573, 0.0, 0.0, 0.0261769],
        ]

        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "quat.csv"
            path.write_text(
                "I0,I1,I2,I3,I4,I5,I6,I7,I8,I9,I10,I11,I12,I13,I14\n"
                + "\n".join(",".join(f"{value:.7f}" for value in values) for values in rows)
                + "\n",
                encoding="utf-8",
            )

            records = parse_vofa_csv(path)
            analysis = analyze_records(records)

        self.assertEqual(len(records), 3)
        self.assertAlmostEqual(analysis.sample_rate_hz, 200.0, places=3)
        self.assertGreater(analysis.quat_angle_p95_deg, 0.9)
        self.assertLess(analysis.quat_angle_p95_deg, 1.2)

    def test_parses_core_replay_csv_and_infers_rate_from_time(self):
        rows = [
            [0.000, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.005, 0.0, 0.0, 9.80665, 0.0, 0.0, 10.0, 0.0, 0.0, 0.2, 0.0, 0.0, 0.3],
            [0.010, 0.0, 0.0, 9.80665, 0.0, 0.0, 10.0, 0.0, 0.0, 0.4, 0.0, 0.0, 0.6],
        ]

        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "core.csv"
            path.write_text(
                "I0,I1,I2,I3,I4,I5,I6,I7,I8,I9,I10,I11,I12\n"
                + "\n".join(",".join(f"{value:.6f}" for value in values) for values in rows)
                + "\n",
                encoding="utf-8",
            )

            records = parse_vofa_csv(path)
            analysis = analyze_records(records)

        self.assertEqual(len(records), 3)
        self.assertAlmostEqual(analysis.sample_rate_hz, 200.0, places=3)
        self.assertAlmostEqual(analysis.effective_yaw_delta_deg, 0.2, places=3)

    def test_ignores_stale_rows_and_reports_dynamic_yaw_growth(self):
        rows = [
            row(14.0, 10.0, bias_ready=1.0),
            row(0.0, 0.0, bias_ready=0.0),
            row(0.0, -0.1, bias_ready=0.0),
            row(0.1, 0.0, bias_ready=1.0),
            row(2.0, 0.0, bias_ready=1.0, gyro_norm=120.0, acc_trust=0.0),
            row(4.0, 0.0, bias_ready=1.0, gyro_norm=150.0, acc_trust=0.0),
            row(4.1, 0.0, bias_ready=1.0, gyro_norm=0.1, acc_trust=1.0, static_time=0.5),
            row(4.1, 0.0, bias_ready=1.0, gyro_norm=0.1, acc_trust=1.0, static_time=1.0),
        ]

        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "vofa.csv"
            path.write_text(
                "I0,I1,I2,I3,I4,I5,I6,I7,I8,I9,I10,I11,I12,I13,I14,I15,I16,I17,I18,I19,I20,I21,I22,I23,I24,I25,I26,I27,I28,I29,I30,I31,I32,I33,I34,I35\n"
                + "\n".join(",".join(f"{value:.6f}" for value in values) for values in rows)
                + "\n",
                encoding="utf-8",
            )

            records = parse_vofa_csv(path)
            analysis = analyze_records(records)

        self.assertEqual(analysis.effective_start_index, 3)
        self.assertAlmostEqual(analysis.effective_yaw_delta_deg, 4.0, places=3)
        self.assertEqual(analysis.counts["abs_yaw_error_gt_3deg"], 3)
        self.assertEqual(analysis.runs[0].kind, "static")
        self.assertEqual(analysis.runs[1].kind, "dynamic")
        self.assertAlmostEqual(analysis.runs[1].yaw_delta_deg, 2.0, places=3)
        self.assertEqual(analysis.runs[-1].kind, "static")


if __name__ == "__main__":
    unittest.main()
