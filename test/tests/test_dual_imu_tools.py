import csv
import io
import json
import math
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np


TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import analyze_dual_imu as analyze
import capture_dual_imu as capture
import dual_imu_schema as schema


def yaw_quaternion(degrees):
    half = math.radians(degrees) / 2.0
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def base_row(time_s=0.0):
    row = [0.0] * schema.FLOAT_COUNT
    row[12] = row[13] = row[16] = row[19] = time_s
    row[40:43] = [1.0, 1.0, 1.0]
    return row


class SchemaAndCaptureTests(unittest.TestCase):
    def test_schema_starts_with_three_pitch_yaw_roll_groups(self):
        self.assertEqual(56, schema.FLOAT_COUNT)
        self.assertEqual(56, len(schema.CSV_HEADER))
        self.assertEqual(len(schema.CSV_HEADER), len(set(schema.CSV_HEADER)))
        self.assertEqual([
            "icm45686_pitch", "icm45686_yaw", "icm45686_roll",
            "icm42688_pitch", "icm42688_yaw", "icm42688_roll",
            "yis_algorithm_pitch", "yis_algorithm_yaw", "yis_algorithm_roll",
        ], schema.CSV_HEADER[:9])
        self.assertEqual("yis_unreliable", schema.CSV_HEADER[-1])
        self.assertIn("installation_calibrated", schema.CSV_HEADER)
        self.assertEqual(b"\x00\x00\x80\x7f", schema.JUSTFLOAT_TAIL)

    def test_decoder_recovers_fragmented_frames_and_ignores_garbage(self):
        first = [float(index) for index in range(schema.FLOAT_COUNT)]
        second = [float(index + 100) for index in range(schema.FLOAT_COUNT)]
        encoded = (
            b"unframed garbage"
            + struct.pack(f"<{schema.FLOAT_COUNT}f", *first)
            + schema.JUSTFLOAT_TAIL
            + b"bad"
            + struct.pack(f"<{schema.FLOAT_COUNT}f", *second)
            + schema.JUSTFLOAT_TAIL
        )
        decoder = capture.JustFloatDecoder()
        rows = []
        for size in [1, 7, 103, 2, 211, 19, 999]:
            rows.extend(decoder.feed(encoded[:size]))
            encoded = encoded[size:]
        rows.extend(decoder.feed(encoded))
        self.assertEqual([first, second], rows)

    def test_capture_refuses_to_overwrite_existing_raw_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "capture.csv"
            output.write_text("do not replace", encoding="utf-8")
            with self.assertRaises(FileExistsError):
                capture.capture_stream(io.BytesIO(b""), output)
            self.assertEqual("do not replace", output.read_text(encoding="utf-8"))


class AnalysisTests(unittest.TestCase):
    def test_counter_deltas_and_time_gaps_preserve_resets(self):
        rows = [base_row(t) for t in [0.0, 0.01, 0.05, 0.02, 0.03]]
        rows[0][48:53] = list(range(10, 15))
        rows[-1][48:53] = list(range(12, 17))
        timing = analyze.timing_metrics(rows)
        deltas = analyze.fault_counter_deltas(rows)
        self.assertEqual(1, timing["nonpositive_time_steps"])
        self.assertEqual(1, timing["gap_count"])
        self.assertAlmostEqual(0.04, timing["largest_positive_dt_s"])
        self.assertEqual(2, deltas["icm45686_sequence_gaps"])
        self.assertEqual(2, deltas["yis_timestamp_fallbacks"])

    def test_quaternion_identity_and_known_ten_degree_yaw_error(self):
        identity = [[1.0, 0.0, 0.0, 0.0]]
        yaw10 = [yaw_quaternion(10.0)]
        exact = analyze.attitude_error_metrics(identity, identity)
        error = analyze.attitude_error_metrics(yaw10, identity)
        self.assertAlmostEqual(0.0, exact["quaternion_deg"]["max"], places=10)
        self.assertAlmostEqual(10.0, error["quaternion_deg"]["max"], places=7)
        self.assertAlmostEqual(10.0, error["yaw_deg"]["max"], places=7)
        self.assertAlmostEqual(0.0, error["roll_deg"]["max"], places=7)

    def test_metric_summary_reports_p50_p95_and_max(self):
        metrics = analyze.metric_summary([0.0, 10.0, 20.0, 30.0, 40.0])
        self.assertEqual({"p50": 20.0, "p95": 38.0, "max": 40.0}, metrics)

    def test_initial_yaw_gauge_alignment_removes_constant_offset(self):
        estimated = [yaw_quaternion(v) for v in [30.0, 35.0, 40.0]]
        reference = [yaw_quaternion(v) for v in [0.0, 5.0, 10.0]]
        unaligned = analyze.attitude_error_metrics(estimated, reference)
        aligned = analyze.attitude_error_metrics(
            estimated, reference, align_initial_yaw=True
        )
        self.assertAlmostEqual(30.0, unaligned["yaw_deg"]["p50"], places=7)
        self.assertLess(aligned["yaw_deg"]["max"], 1e-8)
        self.assertEqual("initial-yaw gauge aligned; not absolute yaw", aligned["yaw_basis"])

    def test_recovers_known_five_degree_installation_rotation(self):
        icm = [[1, 0, 0], [0, 2, 0], [1, 1, 1], [-2, 1, 0.5]]
        angle = math.radians(5.0)
        rotation = [
            [math.cos(angle), -math.sin(angle), 0.0],
            [math.sin(angle), math.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
        yis = [
            [sum(rotation[i][j] * vector[j] for j in range(3)) for i in range(3)]
            for vector in icm
        ]
        result = analyze.best_fit_installation_rotation(icm, yis)
        self.assertAlmostEqual(5.0, result["angle_deg"], places=7)
        self.assertLess(result["rms_residual"], 1e-10)

    def test_analyze_csv_writes_sibling_derived_json_and_leaves_raw_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            raw = Path(directory) / "capture.csv"
            rows = [base_row(0.0), base_row(0.01)]
            with raw.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(schema.CSV_HEADER)
                writer.writerows(rows)
            original = raw.read_bytes()
            output = analyze.analyze_csv(raw, align_initial_yaw=True)
            self.assertEqual(raw.with_name("capture_analysis.json"), output)
            self.assertEqual(original, raw.read_bytes())
            report = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(2, report["row_count"])
            self.assertEqual(3, len(report["comparisons"]))
            self.assertFalse(report["absolute_yaw_claimed"])

    def test_startup_zero_quaternions_are_excluded_instead_of_crashing(self):
        startup = [0.0] * schema.FLOAT_COUNT
        startup[0] = 0.0
        ready = base_row(0.01)
        report = analyze.build_report([startup, ready])
        self.assertEqual(2, report["row_count"])
        self.assertEqual(1, report["attitude_valid_row_count"])
        self.assertTrue(
            report["comparisons"]["icm45686_algorithm_vs_yis_reference"]["available"]
        )

    def test_yis_only_initialization_still_produces_reference_comparison(self):
        row = base_row(0.01)
        row[40:42] = [0.0, 0.0]
        report = analyze.build_report([row])
        self.assertTrue(
            report["comparisons"]["yis_raw_algorithm_vs_yis_reference"]["available"]
        )
        self.assertFalse(
            report["comparisons"]["icm45686_algorithm_vs_yis_reference"]["available"]
        )

    def test_installation_pairing_interpolates_yis_by_sensor_timestamp(self):
        rows = []
        for index, t in enumerate([0.00, 0.01, 0.02, 0.03]):
            row = base_row(t)
            row[13] = t
            row[19] = t + 0.005
            row[25:28] = [20.0 + 100.0 * t, 15.0, 12.0]
            row[37:40] = [20.0 + 100.0 * (t + 0.005), 15.0, 12.0]
            rows.append(row)
        icm, yis = analyze._time_aligned_gyro_pairs(np.asarray(rows, dtype=float))
        self.assertGreaterEqual(len(icm), 2)
        np.testing.assert_allclose(icm, yis, atol=1e-10)

    def test_rejects_wrong_header_instead_of_silently_cleaning(self):
        with tempfile.TemporaryDirectory() as directory:
            raw = Path(directory) / "bad.csv"
            raw.write_text("a,b\n1,2\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                analyze.analyze_csv(raw)


if __name__ == "__main__":
    unittest.main()
