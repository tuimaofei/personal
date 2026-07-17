import csv
import tempfile
import unittest
from pathlib import Path

from tools.imu_vofa_capture.capture_model import EXPECTED_FIELDS, CaptureRecord, write_csv


class CaptureModelTest(unittest.TestCase):
    def test_expected_field_count_matches_firmware_frame(self):
        self.assertEqual(len(EXPECTED_FIELDS), 17)
        self.assertEqual(
            EXPECTED_FIELDS,
            [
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
            ],
        )

    def test_write_csv_with_named_fields(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "capture.csv"
            values = [float(i) for i in range(17)]
            records = [CaptureRecord(pc_time_s=1.5, sample_index=7, values=values)]

            write_csv(output, records)

            with output.open("r", newline="") as handle:
                rows = list(csv.DictReader(handle))

        self.assertEqual(rows[0]["pc_time_s"], "1.500000")
        self.assertEqual(rows[0]["sample_index"], "7")
        self.assertEqual(rows[0]["frame_float_count"], "17")
        self.assertEqual(rows[0]["t_s"], "0.000000")
        self.assertEqual(rows[0]["yis_q3"], "10.000000")
        self.assertEqual(rows[0]["att_q3"], "14.000000")
        self.assertEqual(rows[0]["yis_yaw_deg"], "15.000000")
        self.assertEqual(rows[0]["att_yaw_deg"], "16.000000")

    def test_write_csv_with_mismatched_field_count(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "capture.csv"
            records = [CaptureRecord(pc_time_s=2.0, sample_index=1, values=[9.0, 8.0])]

            write_csv(output, records)

            with output.open("r", newline="") as handle:
                rows = list(csv.DictReader(handle))

        self.assertEqual(rows[0]["frame_float_count"], "2")
        self.assertEqual(rows[0]["field_00"], "9.000000")
        self.assertEqual(rows[0]["field_01"], "8.000000")


if __name__ == "__main__":
    unittest.main()
